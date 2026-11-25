/*
 * Lab 07: self-balancing robot, PID on pitch, speed command from the joysticks.
 *
 * Gamepad:  Left stick up/down     forward / reverse speed command (ramps to the stick value)
 *           Right stick left/right steer (neutral when released)
 *           B  stop: zero the speed and steering until both sticks are centred again
 *           START  exit
 * Default is BALANCE IN PLACE: the sticks are ignored (speed and steering stay zero) and the robot only
 * tries to hold its balance angle. Add --drive to turn the sticks on. --kv 0 switches the speed-to-pitch
 * hold off (pure pitch PID); the default Kv in balance_ctrl.h also tries to hold the robot in place.
 *   sudo ./lab07 --kp 0.015 --ki 0 --kd 0.005                 balance in place
 *   sudo ./lab07 --drive --kp 0.015 --ki 0.005 --kd 0.005     sticks on
 * Steering strength grows with speed (full at STEER_FULL_SPEED), so it veers while moving and never
 * pivots on the spot.
 *
 * Tuning window: sudo -E ./lab07 --gui   (on the Jetson's own screen) opens a window with sliders for the
 * balance angle, Kp, Ki, Kd, Kv, a speed value and the run length. Two modes: free balance (pure pitch PID,
 * the robot rolls back and forth, sticks ignored) and hold + drive (Kv on, speed value plus the sticks).
 * The deadband compensation has an on/off switch (--no-deadband sets it off at the start). The motors only
 * run between Start and Stop: Start opens a new CSV, the robot is held near the angle until the motors go
 * live, and the run ends when the run length is up, on Stop, or on a safety trip. The program keeps running,
 * so change the gains and press Start again. Every change is written to lab07_<time>_gui_changes.csv.
 *
 * Gains and angle: defaults are in robot_params.h. For tuning, set them on the command line (no rebuild):
 *   sudo ./lab07 --theta0 3 --kp 0.02 --ki 0 --kd 0.002 --kv 0
 *   --theta0 is in degrees from the saved zero; it is refused if it is within 2.5 deg of a block stop.
 *   sudo ./lab07 --kp 0.015 --ki 0 --kd 0       P only
 *   sudo ./lab07 --kp 0.015 --ki 0 --kd 0.005   P + D
 *   sudo ./lab07 --kp 0.015 --ki 0.005 --kd 0.005   P + D + I (the defaults)
 * The gains used are printed and put in the CSV file name.
 *           (check the mapping with no motors: make joystick_test && sudo ./joystick_test)
 * Gains, limits and safety values are in balance_ctrl.h (TUNING BLOCK).
 *
 * Pitch zero: the midpoint of the IMU readings at the two block stops (Lab 05 rule). Run
 *   sudo ./lab07 --cal    to measure it: hold the robot on the forward stop and press X, then
 *                         hold it on the back stop and press B. The zero is saved in pitch_zero.txt next to the lab07 program
 *                         and used by every later run. Without a file, balance_ctrl.h defaults are used.
 *
 *   sudo ./lab07 --cal-balance   with NO stopper: hold the robot balanced (or let it balance), press X; it
 *                         averages 3 s of pitch and saves that as the zero. No stops are saved, so the
 *                         block-rest trip is off.
 *   sudo ./lab07 --zero 4.2   type the IMU pitch (raw frame) to use as zero; also saved without stops.
 * The IMU pitch is measured against gravity (BNO055 NDOF fusion), so a saved zero stays valid between
 * runs; redo it only if the IMU is remounted or the weight moves.
 *
 * Robot must be supported above the floor for the sensor and polarity checks.
 * Run with sudo (sysfs PWM and GPIO). Writes lab07_YYYYmmdd_HHMMSS.csv here.
 */
#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <linux/input.h>

#include "balance_ctrl.h"
#include "encoder.h"
#include "gamepad.h"
#include "imu.h"
#include "pwm.h"
#include "tune_shared.h"
#include <pthread.h>

#define LOOP_NS        ((long)(ROBOT_LOOP_PERIOD_S * 1e9 + 0.5))
#define LOG_MS         ROBOT_LOG_PERIOD_MS
#define CONNECT_WAIT_MS 10000
#define LEFT_CH        ROBOT_LEFT_CH
#define RIGHT_CH       ROBOT_RIGHT_CH
#define FEEDBACK_ENC   ROBOT_FEEDBACK_ENC
#define PITCH_ZERO_DEG ROBOT_PITCH_RAW_UPRIGHT_DEG
#define RATE_WINDOW_STEPS ROBOT_RATE_WINDOW_STEPS
#define RATE_FILTER    ROBOT_RATE_FILTER

#define BTN_ZERO_SPEED BTN_SOUTH  /* B */
#define BTN_EXIT       BTN_START
#define BTN_CAL_FWD    BTN_WEST   /* X on the Lab 06 pad (calibration only) */
#define BTN_CAL_FWD_ALT BTN_NORTH /* X on pads that report X and Y the other way round (ZhiXu pad, 11/11) */
#define BTN_CAL_BACK   BTN_SOUTH  /* B: record the back stop (calibration only) */
#define ZERO_NAME      "pitch_zero.txt"   /* stored next to the lab07 program, wherever it is run from */
#define CAL_SAMPLES    100        /* 1 s of 10 ms samples */
#define CAL_MAX_SPREAD 1.0        /* deg: robot must be held still or the average means nothing */

static volatile sig_atomic_t running = 1;
static void on_signal(int sig) { (void)sig; running = 0; }

static void tick(struct timespec *next)
{
    next->tv_nsec += LOOP_NS;
    if (next->tv_nsec >= 1000000000L) { next->tv_nsec -= 1000000000L; next->tv_sec++; }
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, next, NULL);
}

static long elapsed_ms(const struct timespec *start)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (now.tv_sec - start->tv_sec) * 1000L + (now.tv_nsec - start->tv_nsec) / 1000000L;
}

static double wrap180(double a)
{
    if (!isfinite(a)) return 180.0;
    while (a > 180.0) a -= 360.0;
    while (a <= -180.0) a += 360.0;
    return a;
}

static char zero_path[512] = ZERO_NAME;

static void find_zero_path(void)
{
    char exe[400];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (n <= 0) return;
    exe[n] = '\0';
    char *slash = strrchr(exe, '/');
    if (!slash) return;
    *slash = '\0';
    snprintf(zero_path, sizeof zero_path, "%s/%s", exe, ZERO_NAME);
}

static double raw_pitch(void)
{
    return wrap180(PITCH_ZERO_DEG - get_imu_pitch());   /* deg, before the zero is subtracted */
}

/* Average the pitch for 1 s while the robot is held on a stop. Returns 0 and the mean, or -1 if it moved. */
static int sample_stop(double *mean)
{
    double sum = 0.0, lo = 1e9, hi = -1e9;
    for (int i = 0; i < CAL_SAMPLES && running; i++) {
        double p = raw_pitch();
        sum += p; if (p < lo) lo = p; if (p > hi) hi = p;
        struct timespec d = { 0, 10000000L };
        nanosleep(&d, NULL);
    }
    *mean = sum / CAL_SAMPLES;
    printf("  read %+.2f deg (moved %.2f deg)\n", *mean, hi - lo);
    return (hi - lo) <= CAL_MAX_SPREAD ? 0 : -1;
}

static int btn_x(void) { return gp_get_button(BTN_CAL_FWD) || gp_get_button(BTN_CAL_FWD_ALT); }

static int wait_button(int code)
{
    while (running && gp_is_connected() && !(code == BTN_CAL_FWD ? btn_x() : gp_get_button(code))) {
        struct timespec d = { 0, 10000000L };
        nanosleep(&d, NULL);
    }
    while (running && (code == BTN_CAL_FWD ? btn_x() : gp_get_button(code))) {          /* wait for release */
        struct timespec d = { 0, 10000000L };
        nanosleep(&d, NULL);
    }
    return running && gp_is_connected();
}

/* Move to both ends and take the average (Josue's Lab 05 method). Returns the zero, or NAN. */
static double calibrate_zero(void)
{
    double f, b;
    do {
        printf("Hold the robot on the FORWARD stop, keep it still, press X.\n");
        if (!wait_button(BTN_CAL_FWD)) return NAN;
    } while (sample_stop(&f) != 0 && running && printf("  moved too much, try again\n"));
    do {
        printf("Hold the robot on the BACK stop, keep it still, press B.\n");
        if (!wait_button(BTN_CAL_BACK)) return NAN;
    } while (sample_stop(&b) != 0 && running && printf("  moved too much, try again\n"));
    double zero = 0.5 * (f + b);
    printf("Zero = midpoint %+.3f deg. Stops are at %+.3f (forward) and %+.3f (back) from the zero.\n",
           zero, f - zero, b - zero);
    FILE *z = fopen(zero_path, "w");
    if (z) { fprintf(z, "%.4f %.4f %.4f\n", zero, f, b); fclose(z); printf("Saved to %s\n", zero_path); }
    else perror(zero_path);
    return zero;
}

/* File holds: zero, forward stop raw, back stop raw. stops[] gets the stops measured from the zero. */
/* Balance-point calibration (no stopper): average 3 s of raw pitch while the robot is held balanced. */
static double calibrate_balance(void)
{
    printf("Hold the robot balanced (or let it balance), keep it still, press X.\n");
    if (!wait_button(BTN_CAL_FWD)) return NAN;
    double sum = 0.0, lo = 1e9, hi = -1e9;
    for (int i = 0; i < 3 * CAL_SAMPLES && running; i++) {
        double p = raw_pitch();
        sum += p; if (p < lo) lo = p; if (p > hi) hi = p;
        struct timespec d = { 0, 10000000L };
        nanosleep(&d, NULL);
    }
    double zero = sum / (3 * CAL_SAMPLES);
    printf("  balance point %+.3f deg (moved %.2f deg)\n", zero, hi - lo);
    if (hi - lo > 2.0 * CAL_MAX_SPREAD) { printf("  moved too much, not saved. Try again.\n"); return NAN; }
    return zero;
}

static void save_zero_only(double zero)
{
    FILE *z = fopen(zero_path, "w");
    if (z) { fprintf(z, "%.4f nan nan\n", zero); fclose(z); printf("Saved zero %+.3f deg to %s (no stops)\n", zero, zero_path); }
    else perror(zero_path);
}

/* Save a new zero but keep the block stops (raw IMU frame) so the block-rest trip stays on. */
static void save_zero_keep_stops(double zero, double stop_fwd_raw, double stop_back_raw)
{
    FILE *z = fopen(zero_path, "w");
    if (z) { fprintf(z, "%.4f %.4f %.4f\n", zero, stop_fwd_raw, stop_back_raw); fclose(z); printf("Saved zero %+.3f deg to %s\n", zero, zero_path); }
    else perror(zero_path);
}

static double load_zero(double stops[2])
{
    double zero, f, b;
    stops[0] = STOP_FWD_RAW_DEG  - PITCH_ZERO_DEFAULT_DEG;
    stops[1] = STOP_BACK_RAW_DEG - PITCH_ZERO_DEFAULT_DEG;
    FILE *z = fopen(zero_path, "r");
    if (z && fscanf(z, "%lf %lf %lf", &zero, &f, &b) == 3 && isfinite(zero)) {
        fclose(z);
        stops[0] = f - zero;      /* NAN when the file has no stops */
        stops[1] = b - zero;
        if (isfinite(f) && isfinite(b))
            printf("Pitch zero %+.3f deg, stops %+.2f / %+.2f (from %s)\n", zero, stops[0], stops[1], zero_path);
        else
            printf("Pitch zero %+.3f deg, no stops saved: block-rest trip off (from %s)\n", zero, zero_path);
        return zero;
    }
    if (z) fclose(z);
    printf("Pitch zero %+.3f deg (Lab 05 default; run with --cal to measure)\n", PITCH_ZERO_DEFAULT_DEG);
    return PITCH_ZERO_DEFAULT_DEG;
}

static void motors_off(void)
{
    pwm_set_duty(LEFT_CH, 0.0f);
    pwm_set_duty(RIGHT_CH, 0.0f);
}

static void shutdown_hw(void)
{
    motors_off();
    pwm_cleanup();
    enc_cleanup();
    imu_cleanup();
    gp_cleanup();
}

typedef struct {
    FILE *log, *changes;      /* run log, and the record of every gain / angle change */
    double pitch_zero;
    int drive;
    ctrl_t c;
    tune_t *tune;             /* NULL = console only: a trip ends the run */
    const char *err;
} run_t;

/* Tuning window: open the CSV for a new run. The name carries the run number, the mode, the angle and the
 * gains, so every attempt is its own file. Returns 0, or -1 if the file could not be opened. */
static int open_run_log(run_t *r, int run_no, int mode)
{
    ctrl_t *c = &r->c;
    tune_t *tn = r->tune;
    char stamp[32];
    time_t wall = time(NULL);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&wall));
    int idx = 1 - atomic_load(&tn->log_idx);
    snprintf(tn->log_buf[idx], sizeof tn->log_buf[idx], "lab07_%s_run%d_%s_th%g_kp%g_ki%g_kd%g_kv%g%s.csv", stamp, run_no,
             mode == MODE_DRIVE ? "drive" : "free", c->theta0, c->kp, c->ki, c->kd, c->kv, c->deadband_on ? "" : "_nodb");
    r->log = fopen(tn->log_buf[idx], "w");
    if (!r->log) { perror(tn->log_buf[idx]); return -1; }
    fprintf(r->log, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm\n");
    atomic_store(&tn->log_idx, idx);
    return 0;
}

/* Tuning window: a run ends. The log is closed, the motors stay off until the next Start. */
static void end_run(run_t *r, int reason)
{
    static const char *WHY[] = { "", "time is up", "Stop pressed", "past the cutoff", "resting on a block stop", "log file could not be opened",
                                 "the controller was lost during a hold + drive run" };
    if (r->log) { fclose(r->log); r->log = NULL; }
    atomic_store(&r->tune->end_reason, reason);
    printf("Run ended: %s\n", WHY[reason >= 0 && reason <= END_PAD_LOST ? reason : 0]);
}

/* The control loop. Returns when the run ends; r->err says why (NULL = normal exit).
 * Without the tuning window one run lasts until the program ends. With it (r->tune), the motors only run
 * between Start and Stop (or the end of a timed run), and each run has its own log file. */
static void control_loop(run_t *r)
{
    ctrl_t *c = &r->c;
    tune_t *tn = r->tune;
    const char *err = NULL;
    int prev_b = 0, was_live = 0, stopped = 0;
    double pitch = raw_pitch() - r->pitch_zero;
    double pitch_at_window = pitch, rate = 0.0;
    int window_count = 0;
    long next_status_ms = 0;
    int run_active = tn ? 0 : 1;         /* 1 = a run is in progress (motors may go live) */
    int run_no = 0, mode = MODE_FREE, pad_at_start = 0;
    int calib_active = 0, cal_n = 0;                      /* zero calibration (tuning window) */
    long cal_t0 = 0;
    double cal_sum = 0.0, cal_lo = 1e9, cal_hi = -1e9;
    long live_since = -1, log_t0 = 0;    /* elapsed ms when the motors first went live in this run; when the run's log started */
    double last_set[8] = { c->theta0, c->kp, c->ki, c->kd, c->kv, 0.0, 1.0, 0.0 };
    if (tn) {
        last_set[4] = atomic_load(&tn->kv);
        last_set[5] = atomic_load(&tn->mode);
        last_set[6] = atomic_load(&tn->deadband_on);
        last_set[7] = atomic_load(&tn->speed_value);
    }

    struct timespec start, next;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;
    long next_log_ms = elapsed_ms(&start) + LOG_MS;

    while (running) {
        /* 0. Settings and buttons from the tuning window, if there is one. */
        if (tn) {
            if (atomic_load(&tn->quit)) break;
            c->theta0 = atomic_load(&tn->theta0);
            c->kp = atomic_load(&tn->kp);
            c->ki = atomic_load(&tn->ki);
            c->kd = atomic_load(&tn->kd);
            mode = atomic_load(&tn->mode);
            double kv_slider = atomic_load(&tn->kv);
            c->kv = ctrl_mode_kv(mode, kv_slider);            /* free balance: Kv is 0 whatever the slider says */
            c->deadband_on = atomic_load(&tn->deadband_on);
            double now[8] = { c->theta0, c->kp, c->ki, c->kd, kv_slider, mode, c->deadband_on, atomic_load(&tn->speed_value) };
            int changed = 0;
            for (int i = 0; i < 8; i++) if (now[i] != last_set[i]) changed = 1;
            if (changed) {
                fprintf(r->changes, "%ld,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d,%.0f\n", elapsed_ms(&start), now[0], now[1], now[2], now[3],
                        now[4], (int)now[5], (int)now[6], now[7]);
                for (int i = 0; i < 8; i++) last_set[i] = now[i];
            }

            if (atomic_exchange(&tn->stop_req, 0) && run_active) {
                end_run(r, END_STOPPED);
                run_active = 0;
            }
            if (atomic_exchange(&tn->calib_req, 0)) {
                if (run_active || calib_active) {
                    atomic_store(&tn->calib_state, CAL_REFUSED);       /* only with no run in progress */
                } else {
                    calib_active = 1; cal_n = 0; cal_sum = 0.0; cal_lo = 1e9; cal_hi = -1e9;
                    cal_t0 = elapsed_ms(&start);
                    atomic_store(&tn->calib_state, CAL_SAMPLING);
                    printf("Calibrating the zero: hold the robot still at its balance point for %d s.\n", 3);
                }
            }
            if (atomic_exchange(&tn->start_req, 0) && !run_active && !calib_active) {
                ctrl_rearm(c);                                 /* fresh start: clears any trip, waits to arm */
                stopped = 0;
                run_no++;
                atomic_store(&tn->run_no, run_no);
                pad_at_start = gp_is_connected();      /* a pad that is lost later ends a hold + drive run */
                if (open_run_log(r, run_no, mode) == 0) {
                    run_active = 1;
                    live_since = -1;
                    log_t0 = elapsed_ms(&start);
                    next_log_ms = log_t0 + LOG_MS;
                    atomic_store(&tn->end_reason, END_NONE);
                    printf("Run %d started (%s%s). Hold the robot near %.1f deg.\n", run_no,
                           mode == MODE_DRIVE ? "hold + drive" : "free balance", c->deadband_on ? "" : ", deadband off", c->theta0);
                } else {
                    atomic_store(&tn->end_reason, END_LOG_FAILED);
                }
            }
        }

        /* 1. Gamepad. A console run needs it. With the tuning window it is optional: plug it in at any time and
         * press Detect controller. Losing it ends a hold + drive run that started with it; the sticks read 0 without it. */
        int pad = gp_is_connected();
        if (!tn && !pad) { err = "controller disconnected"; break; }
        if (tn && run_active && mode == MODE_DRIVE && pad_at_start && !pad) {
            end_run(r, END_PAD_LOST);
            run_active = 0;
        }
        if (pad && gp_get_button(BTN_EXIT)) break;

        int drive = tn ? (mode == MODE_DRIVE) : r->drive;       /* sticks ignored unless --drive (or hold + drive) */
        double ly = drive ? gp_get_axis(GP_AXIS_LY) : 0.0;
        double rx = drive ? gp_get_axis(GP_AXIS_RX) : 0.0;
        int b = gp_get_button(BTN_ZERO_SPEED);
        if (b && !prev_b) { stopped = 1; ctrl_zero_speed(c); printf("STOP (centre both sticks to resume)\n"); }
        prev_b = b;
        if (stopped && ly == 0.0 && rx == 0.0 && !b) { stopped = 0; printf("Resumed\n"); }
        double want_speed = tn ? ctrl_mode_speed_target(mode, atomic_load(&tn->speed_value), ly) : ctrl_stick_speed(ly);
        ctrl_set_speed(c, stopped ? 0.0 : want_speed, LOOP_MS_DT);
        double steer = stopped ? 0.0 : (tn ? ctrl_mode_steer(mode, rx) : ctrl_stick_steer(rx));   /* strength scales with speed inside ctrl_update */

        /* 2. Measurements. get_imu_pitch() returns 0.0 on a failed read, which becomes a pitch of about
         * 175 deg here, so a failed read trips the cutoff and cuts the motors. (A pitch that repeats
         * exactly is normal at rest: the IMU resolution is 1/16 deg.) */
        double raw = get_imu_pitch();
        pitch = wrap180(PITCH_ZERO_DEG - raw) - r->pitch_zero;   /* deg from the calibrated zero */
        if (++window_count >= RATE_WINDOW_STEPS) {
            double rt = (pitch - pitch_at_window) / (RATE_WINDOW_STEPS * LOOP_MS_DT);
            rate += RATE_FILTER * (rt - rate);
            pitch_at_window = pitch;
            window_count = 0;
        }
        if (tn && calib_active) {                 /* average the raw pitch for 3 s; motors are off (no run) */
            double rf = wrap180(PITCH_ZERO_DEG - raw);
            cal_sum += rf; cal_n++;
            if (rf < cal_lo) cal_lo = rf;
            if (rf > cal_hi) cal_hi = rf;
            long cal_ms = elapsed_ms(&start) - cal_t0;
            atomic_store(&tn->calib_left, 3.0 - cal_ms / 1000.0 > 0.0 ? 3.0 - cal_ms / 1000.0 : 0.0);
            if (cal_ms >= 3000 && cal_n > 0) {
                calib_active = 0;
                if (cal_hi - cal_lo > 2.0 * CAL_MAX_SPREAD) {
                    atomic_store(&tn->calib_state, CAL_MOVED);
                    printf("Calibration failed: the robot moved %.2f deg. Zero unchanged.\n", cal_hi - cal_lo);
                } else {
                    double old_zero = r->pitch_zero, zero = cal_sum / cal_n;
                    if (c->stops_valid) {
                        double f_raw = c->stop_fwd + old_zero, b_raw = c->stop_back + old_zero;      /* stops stay where they are */
                        ctrl_set_stops(c, f_raw - zero, b_raw - zero);
                        save_zero_keep_stops(zero, f_raw, b_raw);
                    } else {
                        save_zero_only(zero);
                    }
                    r->pitch_zero = zero;
                    pitch = rf - zero;                  /* the rate estimate restarts from the new frame */
                    pitch_at_window = pitch; rate = 0.0; window_count = 0;
                    atomic_store(&tn->calib_zero, zero);
                    atomic_store(&tn->calib_state, CAL_DONE);
                    atomic_fetch_add(&tn->calib_seq, 1);
                    printf("Zero is now %+.3f deg (raw frame), moved %.2f deg during the measurement.\n", zero, cal_hi - cal_lo);
                }
            }
        }
        double speed = enc_get_speed(FEEDBACK_ENC);

        /* 3. Controller, then write exactly what is logged. */
        ctrl_in_t in = { pitch, rate, speed, steer };
        ctrl_out_t out;
        int live = 0;
        if (run_active) {
            live = ctrl_update(c, &in, &out);
        } else {                                  /* tuning window, no run: motors off, nothing logged */
            memset(&out, 0, sizeof out);
            out.pitch_target = c->theta0;
            out.error = out.pitch_target - pitch;
        }
        if (live && !was_live) printf("Motors LIVE\n");
        was_live = live;
        if (c->tripped && run_active) {
            if (!tn) {
                err = c->block_rest_ms >= BLOCK_REST_MS ? "resting on a block stop" : "cutoff exceeded";
                motors_off();
            } else {                              /* a trip ends the run; Start begins a new one */
                end_run(r, c->block_rest_ms >= BLOCK_REST_MS ? END_BLOCK_REST : END_CUTOFF);
                run_active = 0;
            }
        }
        if (tn && run_active) {                   /* timed run: the clock starts when the motors go live */
            double secs = atomic_load(&tn->run_secs);
            long t_now = elapsed_ms(&start);
            if (live && live_since < 0) live_since = t_now;
            double left_s = (secs > 0.0 && live_since >= 0) ? secs - (t_now - live_since) / 1000.0 : secs;
            atomic_store(&tn->run_left, left_s > 0.0 ? left_s : 0.0);
            if (secs > 0.0 && live_since >= 0 && left_s <= 0.0) {
                end_run(r, END_TIMER);
                run_active = 0;
                live = 0;
                out.left = out.right = 0.0;       /* nothing is written this pass */
            }
        }
        float l = (float)out.left, rr = (float)out.right;
        if (pwm_set_duty(LEFT_CH, l) < 0 || pwm_set_duty(RIGHT_CH, rr) < 0) {
            err = "pwm_set_duty failed";
            break;
        }
        if (tn) {
            atomic_store(&tn->pitch, pitch);
            atomic_store(&tn->pitch_target, out.pitch_target);
            atomic_store(&tn->speed, speed);
            atomic_store(&tn->speed_cmd, c->speed_cmd);
            atomic_store(&tn->left, (double)l);
            atomic_store(&tn->right, (double)rr);
            atomic_store(&tn->trip_reason, c->block_rest_ms >= BLOCK_REST_MS ? 2 : 1);
            atomic_store(&tn->state, !run_active ? 4 : (c->tripped ? 3 : (live ? 2 : (c->armed ? 1 : 0))));
        }

        /* 4. One row every 20 ms (only while a run is in progress; times count from the start of the run). */
        long t_ms = elapsed_ms(&start);
        if (t_ms >= next_status_ms) {
            printf("t %4.0f s  pitch %+6.2f deg (target %+.1f)  speed %+7.0f edges/s  %s\n", t_ms / 1000.0, pitch,
                   out.pitch_target, speed,
                   !run_active ? "idle (no run)" :
                   c->tripped ? "TRIPPED" : (live ? "LIVE" : (c->armed ? "armed" : "waiting: hold the robot near the target")));
            next_status_ms += 1000;
        }
        if (r->log && t_ms >= next_log_ms) {
            fprintf(r->log, "%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", t_ms - log_t0, c->speed_cmd,
                    speed, pitch, out.pitch_target, out.error, out.pid_output, (double)l, (double)rr);
            next_log_ms += LOG_MS;
            while (next_log_ms <= t_ms) next_log_ms += LOG_MS;
        }
        if (err) break;

        tick(&next);
    }
    motors_off();
    if (tn && r->log) { fclose(r->log); r->log = NULL; }   /* a run was in progress when the program ended */
    r->err = err;
    if (tn) {
        tn->err = err;
        atomic_store(&tn->done, 1);
    }
}

static void *control_thread(void *arg)
{
    control_loop(arg);
    return NULL;
}

int main(int argc, char **argv)
{
    const char *dev = NULL;
    int cal = 0, cal_bal = 0, have_zero = 0;
    double kp = KP, ki = KI, kd = KD, kv = KV;
    int drive = 0, gui = 0, no_deadband = 0;
    double theta0 = THETA0_DEG;
    double typed_zero = 0.0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--cal") == 0) cal = 1;
        else if (strcmp(argv[i], "--cal-balance") == 0) cal_bal = 1;
        else if (strcmp(argv[i], "--drive") == 0) drive = 1;
        else if (strcmp(argv[i], "--gui") == 0) gui = 1;
        else if (strcmp(argv[i], "--no-deadband") == 0) no_deadband = 1;
        else if (strcmp(argv[i], "--theta0") == 0 && i + 1 < argc) theta0 = atof(argv[++i]);
        else if (strcmp(argv[i], "--kv") == 0 && i + 1 < argc) kv = atof(argv[++i]);
        else if (strcmp(argv[i], "--kp") == 0 && i + 1 < argc) kp = atof(argv[++i]);
        else if (strcmp(argv[i], "--ki") == 0 && i + 1 < argc) ki = atof(argv[++i]);
        else if (strcmp(argv[i], "--kd") == 0 && i + 1 < argc) kd = atof(argv[++i]);
        else if (strcmp(argv[i], "--zero") == 0 && i + 1 < argc) { typed_zero = atof(argv[++i]); have_zero = 1; }
        else dev = argv[i];
    }
    find_zero_path();

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (gp_init(dev) != 0) { fprintf(stderr, "gamepad init failed\n"); return 1; }
    if (!gui) {                         /* console runs and calibration need the controller; the tuning window does not */
        printf("Waiting for controller...\n");
        for (int ms = 0; ms < CONNECT_WAIT_MS && running && !gp_is_connected(); ms += 10) {
            struct timespec d = { 0, 10000000L };
            nanosleep(&d, NULL);
        }
        if (!gp_is_connected()) {
            fprintf(stderr, "no controller found\n");
            gp_cleanup();
            return 1;
        }
    }

    if (pwm_init() != 0 || enc_init() != 0 || imu_init() != 0) {
        fprintf(stderr, "init failed (need sudo for sysfs/GPIO/I2C?)\n");
        gp_cleanup();
        return 1;
    }
    motors_off();
    double pitch_zero = PITCH_ZERO_DEFAULT_DEG;
    double stops[2] = { 0, 0 };
    if (have_zero) {
        save_zero_only(typed_zero);
        shutdown_hw();
        return 0;
    }
    if (cal_bal) {
        pitch_zero = calibrate_balance();
        if (isfinite(pitch_zero)) save_zero_only(pitch_zero);
        shutdown_hw();
        return isfinite(pitch_zero) ? 0 : 1;
    }
    if (cal) {
        pitch_zero = calibrate_zero();
        shutdown_hw();
        if (!isfinite(pitch_zero)) { fprintf(stderr, "calibration cancelled\n"); return 1; }
        return 0;                       /* calibration only: run again without --cal to balance */
    } else {
        pitch_zero = load_zero(stops);
    }

    if (gui && !tune_gui_available()) {
        fprintf(stderr, "no display for the tuning window. Run it on the Jetson's own screen, with: sudo -E ./lab07 --gui\n");
        shutdown_hw();
        return 1;
    }

    char fname[160], cname[180];
    time_t wall = time(NULL);
    char stamp[32];
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&wall));
    snprintf(fname, sizeof fname, "lab07_%s_th%g_kp%g_ki%g_kd%g%s%s.csv", stamp, theta0, kp, ki, kd, drive ? "_drive" : "", gui ? "_gui" : "");
    snprintf(cname, sizeof cname, "lab07_%s%s_changes.csv", stamp, gui ? "_gui" : "");
    /* Console run: one log for the whole run. Tuning window: no session log; every Start opens its own file. */
    FILE *log = gui ? NULL : fopen(fname, "w");
    if (!gui) {
        if (!log) { perror(fname); shutdown_hw(); return 1; }
        fprintf(log, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm\n");
    }
    FILE *changes = gui ? fopen(cname, "w") : NULL;
    if (gui) {
        if (!changes) { perror(cname); shutdown_hw(); return 1; }
        fprintf(changes, "time_ms,theta0_deg,kp,ki,kd,kv,mode,deadband,speed_value_edges_per_s\n");
        fprintf(changes, "0,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d,%.0f\n", theta0, kp, ki, kd, kv, drive ? MODE_DRIVE : MODE_FREE, !no_deadband, 0.0);
    }

    if (gui && !gp_is_connected())
        printf("No controller yet. Free balance works without one; for hold + drive, connect it and press Detect controller in the window.\n");
    if (gui)
        printf("Tuning window: changes log to %s. Each run (Start in the window) writes its own lab07_<time>_run<N>_*.csv.\n"
               "Motors stay off until you press Start and hold the robot near %.1f deg for %d ms.\n", cname, theta0, ARM_HOLD_MS);
    else
        printf("Logging to %s\nHold the robot near %.1f deg; motors go live after %d ms inside +/-%.1f deg.\n"
               "Left stick speed, right stick steer, B stop, START exit.\n",
               fname, theta0, ARM_HOLD_MS, ARM_BAND_DEG);

    static run_t run;
    run.log = log; run.changes = changes; run.pitch_zero = pitch_zero; run.drive = drive;
    ctrl_init(&run.c);
    ctrl_set_stops(&run.c, stops[0], stops[1]);
    run.c.kp = kp; run.c.ki = ki; run.c.kd = kd; run.c.kv = kv; run.c.theta0 = theta0;
    run.c.deadband_on = !no_deadband;
    printf("Angle %g deg, Kp %g, Ki %g, Kd %g, Kv %g. %s\n", theta0, kp, ki, kd, kv,
           drive ? "Sticks ON." : "Balance in place only: sticks are ignored (add --drive to use them).");

    /* Allowed balance angles: inside half the cutoff, and outside the "resting on a stop" zone. */
    double lo = -0.5 * CUT_BACK_DEG, hi = 0.5 * CUT_FWD_DEG;
    if (run.c.stops_valid) {
        double sh = run.c.stop_fwd > run.c.stop_back ? run.c.stop_fwd : run.c.stop_back;
        double sl = run.c.stop_fwd > run.c.stop_back ? run.c.stop_back : run.c.stop_fwd;
        if (sl + NEAR_BLOCK_DEG > lo) lo = sl + NEAR_BLOCK_DEG;
        if (sh - NEAR_BLOCK_DEG < hi) hi = sh - NEAR_BLOCK_DEG;
    }
    if (theta0 < lo || theta0 > hi) {
        fprintf(stderr, "--theta0 %g is outside the allowed range %.2f to %.2f deg (it must stay %.1f deg away from the block stops "
                "and inside half the cutoff). Nothing was started.\n", theta0, lo, hi, NEAR_BLOCK_DEG);
        if (log) fclose(log);
        if (changes) fclose(changes);
        shutdown_hw();
        return 1;
    }

    if (gui) {
        static tune_t tn;
        tn.theta0_min = lo; tn.theta0_max = hi;
        tn.d_theta0 = THETA0_DEG; tn.d_kp = KP; tn.d_ki = KI; tn.d_kd = KD; tn.d_kv = KV;
        atomic_store(&tn.theta0, theta0); atomic_store(&tn.kp, kp); atomic_store(&tn.ki, ki);
        atomic_store(&tn.kd, kd); atomic_store(&tn.kv, kv);
        atomic_store(&tn.speed_value, 0.0);
        atomic_store(&tn.run_secs, 10.0);                       /* a run lasts 10 s of live time unless changed in the window */
        atomic_store(&tn.mode, drive ? MODE_DRIVE : MODE_FREE);  /* free balance unless started with --drive */
        atomic_store(&tn.deadband_on, !no_deadband);
        atomic_store(&tn.state, 4);
        atomic_store(&tn.calib_zero, pitch_zero);
        run.tune = &tn;

        pthread_t th;
        if (pthread_create(&th, NULL, control_thread, &run) != 0) {
            fprintf(stderr, "could not start the control thread\n");
            run.err = "control thread failed";
        } else {
            tune_gui_run(&tn);                 /* returns when the window is closed */
            atomic_store(&tn.quit, 1);
            running = 0;
            pthread_join(th, NULL);
        }
        fclose(changes);
    } else {
        control_loop(&run);
    }

    if (log) fclose(log);
    shutdown_hw();

    if (run.err) { fprintf(stderr, "Stopped: %s.%s%s\n", run.err, gui ? "" : " Log closed: ", gui ? "" : fname); return 1; }
    if (gui) printf("Exit.\n"); else printf("Exit. Log closed: %s\n", fname);
    return 0;
}
