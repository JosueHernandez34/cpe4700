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
#include <sys/stat.h>
#include <dirent.h>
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
#include "fall_ctrl.h"
#include "recover_ctrl.h"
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

#define BTN_ZERO_SPEED BTN_SOUTH  /* B (console runs) */
#define BTN_EXIT       BTN_START
/* Tuning window, hold + drive. A and B by position (A right, B bottom on a Nintendo-layout pad). A pad the kernel reports as a
 * joystick (Switch Pro Controller through hid-generic, no hid-nintendo on this 5.15 kernel) numbers its buttons from
 * BTN_TRIGGER: button 1 = B, 2 = A, 10 = Plus. Both layouts are checked. */
#define BTN_A_PAD      BTN_EAST
#define BTN_A_JOY      BTN_THUMB
#define BTN_B_PAD      BTN_SOUTH
#define BTN_B_JOY      BTN_TRIGGER
#define BTN_EXIT_JOY   BTN_BASE4
#define EXIT_HOLD_MS   1000       /* tuning window: Start/Plus must be held this long to end the program */
#define BTN_CAL_FWD    BTN_WEST   /* X on the Lab 06 pad (calibration only) */
#define BTN_CAL_FWD_ALT BTN_NORTH /* X on pads that report X and Y the other way round (ZhiXu pad, 11/11) */
#define BTN_CAL_BACK   BTN_SOUTH  /* B: record the back stop (calibration only) */
#define ZERO_NAME      "pitch_zero.txt"   /* stored next to the lab07 program, wherever it is run from */
#define CAL_SAMPLES    100        /* 1 s of 10 ms samples */
#define CAL_MAX_SPREAD 1.0        /* deg: robot must be held still or the average means nothing */
#define GUI_THETA0_RANGE 3.0      /* deg: the tuning window balance-angle slider spans -this to +this, in 0.1 deg steps */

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
static int btn_a(void) { return gp_get_button(BTN_A_PAD) || gp_get_button(BTN_A_JOY); }
static int btn_b(void) { return gp_get_button(BTN_B_PAD) || gp_get_button(BTN_B_JOY); }

/* Prints each pad button as it goes down, so the codes of a new pad can be read off the console. */
static void print_new_buttons(void)
{
    static char down[0x300];
    for (int code = BTN_MISC; code < 0x300; code++) {
        int b = gp_get_button(code);
        if (b && !down[code]) printf("Pad button 0x%03x pressed%s\n", code,
                                     (code == BTN_A_PAD || code == BTN_A_JOY) ? " (read as A)" : (code == BTN_B_PAD || code == BTN_B_JOY) ? " (read as B)" : "");
        down[code] = (char)b;
    }
}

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
    FILE *falls;              /* tuning window: one row per fall (fall guard), NULL if it could not be opened */
    FILE *cal;                /* tuning window: one row per judged drive calibration cycle */
    FILE *caught;             /* tuning window: one row each time a hand catch was detected in Drive calibrate */
    double pitch_zero;
    int drive;
    ctrl_t c;
    tune_t *tune;             /* NULL = console only: a trip ends the run */
    const char *err;
} run_t;

/* Tuning window: open the CSV for a new run. The name carries the run number, the mode, the angle and the
 * gains, so every attempt is its own file. Returns 0, or -1 if the file could not be opened. */
/* Drive calibrate: start the learners for a stage from the gains now in the window. Stage 1 tunes the one get-up set (both
 * slots share it); stages 2 and 3 tune the driving sets, [0] backward and [1] forward, and their slow-down times. */
static void cal_stage_setup(tune_t *tn, rw_es_t es[2], int stage, unsigned seed)
{
    if (stage == 1) {
        rw_es_init(&es[0], (rw_gain_t){ atomic_load(&tn->kp_g), atomic_load(&tn->kd_g), atomic_load(&tn->kv_g), 0.0 }, 0, seed);
        es[1] = es[0];
    } else {
        rw_es_init(&es[0], (rw_gain_t){ atomic_load(&tn->kp_r), atomic_load(&tn->kd_r), atomic_load(&tn->kv_r), atomic_load(&tn->wind_b) }, 1, seed);
        rw_es_init(&es[1], (rw_gain_t){ atomic_load(&tn->kp_d), atomic_load(&tn->kd_d), atomic_load(&tn->kv_d), atomic_load(&tn->wind_f) }, 1, seed + 1u);
    }
}
static const char *cal_stage_name(int s)
{
    return s == 1 ? "1 of 3: get up and stabilize" : (s == 2 ? "2 of 3: drive the right way without tipping" : "3 of 3: drive without touching the ground");
}

static int open_run_log(run_t *r, int run_no, int mode)
{
    ctrl_t *c = &r->c;
    tune_t *tn = r->tune;
    char stamp[32];
    time_t wall = time(NULL);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&wall));
    int idx = 1 - atomic_load(&tn->log_idx);
    snprintf(tn->log_buf[idx], sizeof tn->log_buf[idx], "runs/lab07_%s_run%d_%s_th%g_kp%g_ki%g_kd%g_kv%g%s.csv", stamp, run_no,
             mode == MODE_DRIVE ? "drive" : "free", c->theta0, c->kp, c->ki, c->kd, c->kv, c->deadband_on ? "" : "_nodb");
    r->log = fopen(tn->log_buf[idx], "w");
    if (!r->log) { perror(tn->log_buf[idx]); return -1; }
    fprintf(r->log, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm,target_turn\n");
    atomic_store(&tn->log_idx, idx);
    return 0;
}

/* Tuning window: a run ends. The log is closed, the motors stay off until the next Start. */
static void end_run(run_t *r, int reason)
{
    static const char *WHY[] = { "", "time is up", "Stop pressed", "past the cutoff", "resting on a block stop", "log file could not be opened",
                                 "the controller was lost during a hold + drive run", "fall: motors braked and off",
                                 "recovered: got up, drove away from the wedge and held balance" };
    if (r->log) { fclose(r->log); r->log = NULL; }
    atomic_store(&r->tune->end_reason, reason);
    printf("Run ended: %s\n", WHY[reason >= 0 && reason <= END_RECOVER ? reason : 0]);
}

/* The control loop. Returns when the run ends; r->err says why (NULL = normal exit).
 * Without the tuning window one run lasts until the program ends. With it (r->tune), the motors only run
 * between Start and Stop (or the end of a timed run), and each run has its own log file. */
static void control_loop(run_t *r)
{
    ctrl_t *c = &r->c;
    tune_t *tn = r->tune;
    const char *err = NULL;
    int prev_b = 0, prev_a = 0, was_live = 0, stopped = 0, had_pad = 0, a_pickup = 0, run_mode = MODE_FREE;
    long exit_since = -1, next_btn_scan = 0;
    double pitch = raw_pitch() - r->pitch_zero;
    double pitch_at_window = pitch, rate = 0.0;
    int window_count = 0;
    long next_status_ms = 0;
    int run_active = tn ? 0 : 1;         /* 1 = a run is in progress (motors may go live) */
    int run_no = 0, mode = MODE_FREE, pad_at_start = 0;
    fall_t fl;                                            /* fall guard + brake (tuning window, when its checkbox is on) */
    fall_init(&fl);
    recover_t rc;                                         /* wedge recovery (tuning window, MODE_RECOVER) */
    recover_init(&rc);
    int last_rec_phase = -1;
    rw_es_t es[2];                                        /* drive calibration learner, same index as cal_d */
    int cal_stage_run = 1, cal_passed[2] = { 0, 0 };        /* Drive calibrate stage, and which slot passed it (stage 1 uses both for the one standstill set) */
    int zero_cal = 0;                                     /* Calibrate zero done or a live Free balance run in this launch: Drive calibrate needs it */
    cal_dir_t cal_d[2];                                   /* drive calibration: [0] driving backward, [1] driving forward */
    memset(cal_d, 0, sizeof cal_d);
    int calib_active = 0, cal_n = 0;                      /* zero calibration (tuning window) */
    long cal_t0 = 0;
    double cal_sum = 0.0, cal_lo = 1e9, cal_hi = -1e9;
    long live_since = -1, log_t0 = 0;    /* elapsed ms when the motors first went live in this run; when the run's log started */
    double last_set[16] = { c->theta0, c->kp, c->ki, c->kd, c->kv, 0.0, 1.0, 0.0, DEADBAND_DUTY, MAX_DUTY, PITCH_TARGET_RANGE,
                            c->kp, c->ki, c->kd, c->kv, PITCH_TARGET_RANGE };
    if (tn) {
        last_set[4] = atomic_load(&tn->kv);
        last_set[5] = atomic_load(&tn->mode);
        last_set[6] = atomic_load(&tn->deadband_on);
        last_set[7] = atomic_load(&tn->speed_value);
        last_set[8] = atomic_load(&tn->deadband_duty);
        last_set[9] = atomic_load(&tn->max_duty);
        last_set[10] = atomic_load(&tn->kv_range);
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
            mode = atomic_load(&tn->mode);
            c->i_reset = atomic_load(&tn->i_reset);
            c->i_decay_s = atomic_load(&tn->i_decay_s);
            c->kv_damp_rate = atomic_load(&tn->kv_damp_rate);
            c->kff = (mode == MODE_FREE) ? 0.0 : atomic_load(&tn->kff);   /* free balance uses everything except the feedforward */
            c->kp = atomic_load(&tn->kp);
            c->ki = atomic_load(&tn->ki);
            c->kd = atomic_load(&tn->kd);
            mode = atomic_load(&tn->mode);
            double kv_slider = atomic_load(&tn->kv);
            c->kv = ctrl_mode_kv(mode, kv_slider);            /* free balance: Kv is 0 whatever the slider says */
            c->deadband_on = atomic_load(&tn->deadband_on);
            c->deadband_duty = atomic_load(&tn->deadband_duty);
            c->max_duty = atomic_load(&tn->max_duty);
            c->kv_range = atomic_load(&tn->kv_range);
            if ((mode == MODE_CALDRIVE && run_active) || (mode == MODE_RECOVER && run_active) || (mode == MODE_DRIVE && run_active && rc.state == RS_RUN && rc.lifting)) {
                /* getting up and stabilizing: the get-up set takes the standstill slot (standstill is only for sitting still with no commands) */
                c->kp = atomic_load(&tn->kp_g); c->ki = atomic_load(&tn->ki_g); c->kd = atomic_load(&tn->kd_g);
                c->kv = ctrl_mode_kv(mode, atomic_load(&tn->kv_g)); c->kv_range = atomic_load(&tn->kv_range_g);
            }
            {   /* standstill (or get-up) set above; blend toward the driving set as the speed command grows (balance_ctrl.h) */
                double w = ctrl_drive_weight(c->speed_cmd);
                int fw = c->speed_cmd >= 0.0;                 /* driving forward set, or driving backward set */
                double wo = ctrl_outer_weight(c->speed_cmd, atomic_load(&tn->kv_thresh));   /* outer speed loop: standstill inside the threshold, driving outside */
                c->kp = ctrl_blend(c->kp, atomic_load(fw ? &tn->kp_d : &tn->kp_r), w);
                c->ki = ctrl_blend(c->ki, atomic_load(fw ? &tn->ki_d : &tn->ki_r), w);
                c->kd = ctrl_blend(c->kd, atomic_load(fw ? &tn->kd_d : &tn->kd_r), w);
                c->kv = ctrl_blend(c->kv, ctrl_mode_kv(mode, atomic_load(fw ? &tn->kv_d : &tn->kv_r)), wo);
                c->kv_range = ctrl_blend(c->kv_range, atomic_load(fw ? &tn->kv_range_d : &tn->kv_range_r), wo);
            }
            fl.fall_deg = atomic_load(&tn->fall_deg);
            fl.stop_margin = atomic_load(&tn->stop_margin);
            fl.brake_on = atomic_load(&tn->brake_on);
            fl.no_detect = (mode == MODE_DRIVE && !atomic_load(&tn->drive_brake));
            rc.direct = !atomic_load(&tn->getup_burst);                      /* no burst: drive straight off the wedge */   /* Hold + drive: falls ignored, keeps driving */
            fl.k_brake = atomic_load(&tn->brake_mult) / MOTOR_GAIN_KM;
            fl.brake_max = atomic_load(&tn->brake_max);
            fl.dyn = 1;                                       /* the fall angle follows the speed loop's lean target */
            fl.max_lean = atomic_load(&tn->max_lean);
            if (fl.max_lean > 0.0) {                          /* the lean target stays clear of the wedges */
                double lim = fl.max_lean - FALL_LEAN_MARGIN;
                if (lim < 0.5) lim = 0.5;
                if (c->kv_range > lim) c->kv_range = lim;
            }
            atomic_store(&tn->kv_range_used, c->kv_range);
            rc.setdown_deg = atomic_load(&tn->setdown_deg);
            rc.kb = atomic_load(&tn->rec_kb);
            rc.kick_min = atomic_load(&tn->rec_kick);
            rc.accel = atomic_load(&tn->rec_accel);
            rc.lead = atomic_load(&tn->rec_lead);
            rc.kd_catch = atomic_load(&tn->rec_kdc);
            rc.back = (rec_pick_t){ atomic_load(&tn->rec_kick_b), atomic_load(&tn->rec_kb_b), atomic_load(&tn->rec_accel_b),
                                    atomic_load(&tn->rec_lead_b), atomic_load(&tn->rec_kdc_b) };
            rc.drive_speed = atomic_load(&tn->rec_drive_speed);
            rc.drive_ms = (int)(atomic_load(run_active && run_mode == MODE_CALDRIVE ? &tn->cal_drive_s : &tn->rec_drive_s) * 1000.0);
            rc.retries = (int)(atomic_load(&tn->rec_retries) + 0.5);
            double now[16] = { c->theta0, atomic_load(&tn->kp), atomic_load(&tn->ki), atomic_load(&tn->kd), kv_slider, mode, c->deadband_on,
                               atomic_load(&tn->speed_value), c->deadband_duty, c->max_duty, atomic_load(&tn->kv_range),
                               atomic_load(&tn->kp_d), atomic_load(&tn->ki_d), atomic_load(&tn->kd_d), atomic_load(&tn->kv_d), atomic_load(&tn->kv_range_d) };
            int changed = 0;
            for (int i = 0; i < 16; i++) if (now[i] != last_set[i]) changed = 1;
            if (changed) {
                fprintf(r->changes, "%ld,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d,%.0f,%.4f,%.3f,%.2f,%.5f,%.5f,%.5f,%.5f,%.2f\n", elapsed_ms(&start), now[0], now[1], now[2], now[3],
                        now[4], (int)now[5], (int)now[6], now[7], now[8], now[9], now[10], now[11], now[12], now[13], now[14], now[15]);
                fflush(r->changes);
                for (int i = 0; i < 16; i++) last_set[i] = now[i];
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
            if (mode == MODE_CALDRIVE && !zero_cal && !run_active && atomic_exchange(&tn->start_req, 0)) {
                a_pickup = 0;
                printf("Drive calibrate needs the balance point first: in Free balance, balance the robot (set the balance angle) or press Calibrate zero, then come back.\n");
            }
            if (atomic_exchange(&tn->start_req, 0) && !run_active && !calib_active) {
                ctrl_rearm(c);                                 /* fresh start: clears any trip, waits to arm */
                fall_reset(&fl);
                recover_reset(&rc);
                run_mode = mode;
                rc.cont = (mode == MODE_CALDRIVE);              /* only Drive calibrate runs under the get-up/park state machine; hold + drive is plain balancing (12/9, Josue) */
                rc.cal = (mode == MODE_CALDRIVE);              /* drive calibration: the cycle runs by itself from a wedge */
                rc.cal_stop = rc.cal_cancel = rc.cal_ready = 0;
                rc.cal_done[0] = rc.cal_done[1] = 0; rc.blocked_done = 0;
                rc.auto_pending = rc.cal;
                memset(cal_d, 0, sizeof cal_d);
                cal_stage_run = atomic_load(&tn->cal_stage); if (cal_stage_run < 1 || cal_stage_run > 3) cal_stage_run = 1;
                cal_passed[0] = cal_passed[1] = 0;
                cal_stage_setup(tn, es, cal_stage_run, 1u + 2u * (unsigned)run_no);
                if (mode == MODE_CALDRIVE && atomic_load(&tn->cal_learn))
                    printf("Drive calibrate, stage %s. A stage passes after %d drives in a row on the same gains, in both directions.%s\n",
                           cal_stage_name(cal_stage_run), RW_PASS_NEEDED,
                           cal_stage_run == 1 ? " Stage 1 tunes the GET-UP gains (Kp/Kd/Kv) only if a drive fails; the standstill gains are never changed." : "");
                for (int k = 0; k < 2; k++) { atomic_store(&tn->cal_clean[k], 0); atomic_store(&tn->cal_done[k], 0); }
                atomic_store(&tn->cal_cycles, 0); atomic_store(&tn->cal_last_res, -1);
                rc.n_pickups = rc.n_good = rc.n_retries = 0;
                rc.tries_left = rc.retries;                    /* a get-up the user started: up to this many automatic retries */
                if (a_pickup && rc.cont) rc.pickup_req = 1;    /* started with A: get up if it sits on a wedge */
                a_pickup = 0;
                last_rec_phase = -1;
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
                    printf("Run %d started (%s%s). %s\n", run_no,
                           mode == MODE_DRIVE ? "hold + drive" : (mode == MODE_RECOVER ? "wedge recover" : (mode == MODE_CALDRIVE ? "drive calibrate" : "free balance")),
                           c->deadband_on ? "" : ", deadband off",
                           mode == MODE_DRIVE ? "Held upright: arms and balances. Speed value / left stick moves it, right stick steers. A or B: stop moving (centre the sticks to resume)."
                           : mode == MODE_CALDRIVE ? "Leave it still on a wedge: it drives straight off it (away from it), sets down on the other wedge and repeats. B pauses, A resumes."
                                                   : "Hold the robot near the balance angle.");
                } else {
                    atomic_store(&tn->end_reason, END_LOG_FAILED);
                }
            }
        }

        /* 1. Gamepad. A console run needs it. With the tuning window it is optional: plug it in at any time and
         * press Detect controller. Losing it ends a hold + drive run that started with it; the sticks read 0 without it. */
        int pad = gp_is_connected();
        int cont = tn && run_active && rc.cont;               /* hold + drive run under the state machine */
        if (!tn && !pad) { err = "controller disconnected"; break; }
        if (cont && had_pad && !pad) {                        /* pad lost while driving: set it down on a wedge, run goes on */
            printf("Controller lost: setting the robot down on a wedge. Reconnect, then A gets it up.\n");
            rc.setdown_req = 1;
        } else if (tn && run_active && !cont && mode == MODE_DRIVE && pad_at_start && !pad) {
            end_run(r, END_PAD_LOST);
            run_active = 0;
        }
        had_pad = pad;
        if (pad && tn) {                                      /* window: Start/Plus held 1 s ends the program (a stick click may share the code) */
            long tnow = elapsed_ms(&start);
            if (gp_get_button(BTN_EXIT) || gp_get_button(BTN_EXIT_JOY)) {
                if (exit_since < 0) exit_since = tnow;
                if (tnow - exit_since >= EXIT_HOLD_MS) break;
            } else exit_since = -1;
            if (tnow >= next_btn_scan) { print_new_buttons(); next_btn_scan = tnow + 20; }
        } else if (pad && gp_get_button(BTN_EXIT)) break;

        int drive = tn ? (mode == MODE_DRIVE) : r->drive;       /* sticks ignored unless --drive (or hold + drive) */
        double ly = drive ? gp_get_axis(GP_AXIS_LY) : 0.0;
        double rx = drive ? gp_get_axis(GP_AXIS_RX) : 0.0;
        int a = 0, b;
        if (tn) {
            a = pad && btn_a();
            b = pad && btn_b();
            if (a && !prev_a) {
                if (!run_active) {                            /* A with no run: start one in hold + drive */
                    if (!calib_active) {
                        if (atomic_load(&tn->mode) != MODE_CALDRIVE) atomic_store(&tn->mode, MODE_DRIVE);   /* Drive calibrate stays selected */
                        atomic_store(&tn->start_req, 1);
                        a_pickup = 1;
                        printf("A: starting a hold + drive run\n");
                    }
                } else if (cont && recover_balancing(&rc, &fl)) {   /* upright: brake to a standstill */
                    stopped = 1; ctrl_zero_speed(c);
                    printf("A: BRAKE to a standstill (centre both sticks to drive again)\n");
                } else if (!cont && mode == MODE_DRIVE) {     /* plain hold + drive: A stops the movement, it keeps balancing */
                    stopped = 1; ctrl_zero_speed(c);
                    printf("A: STOP moving (centre both sticks to drive again)\n");
                } else if (cont && rc.state == RS_WAIT) {     /* parked: get up */
                    rc.pickup_req = 1;
                    rc.tries_left = rc.retries;
                    printf("A: get up\n");
                }
            }
            if (b && !prev_b && !cont && mode == MODE_DRIVE && run_active) {
                stopped = 1; ctrl_zero_speed(c);
                printf("B: STOP moving (centre both sticks to drive again)\n");
            }
            if (b && !prev_b && cont) {
                rc.setdown_req = 1;
                printf("B: setting down on the nearest wedge\n");
            }
        } else {
            b = gp_get_button(BTN_ZERO_SPEED);
            if (b && !prev_b) { stopped = 1; ctrl_zero_speed(c); printf("STOP (centre both sticks to resume)\n"); }
        }
        prev_a = a;
        prev_b = b;
        if (stopped && ly == 0.0 && rx == 0.0 && !b && !a) { stopped = 0; printf("Resumed\n"); }
        double want_speed = tn ? ctrl_mode_speed_target(mode, atomic_load(&tn->speed_value), ly) : ctrl_stick_speed(ly);
        rc.user_speed = stopped ? 0.0 : want_speed;
        if (!(tn && run_active && (run_mode == MODE_RECOVER || rc.cont)))   /* the state machine sets the speed command itself */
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
                    zero_cal = 1;
                    atomic_fetch_add(&tn->calib_seq, 1);
                    printf("Zero is now %+.3f deg (raw frame), moved %.2f deg during the measurement.\n", zero, cal_hi - cal_lo);
                }
            }
        }
        double speed = 0.5 * (enc_get_speed(LEFT_CH) + enc_get_speed(RIGHT_CH));   /* both wheels: the speed loop used the left encoder only (Lab 4: both read +, same size, for +duty) */

        /* 3. Controller, then write exactly what is logged. */
        ctrl_in_t in = { pitch, rate, speed, steer };
        ctrl_out_t out;
        int live = 0;
        long t_pass = elapsed_ms(&start);
        int rec_mode = tn && run_active && (run_mode == MODE_RECOVER || rc.cont);
        int guard = rec_mode || (tn && atomic_load(&tn->fall_on));
        if (run_active && guard) {
            fall_in_t fi = { t_pass, pitch, rate, speed, (enc_get_count(LEFT_CH) + enc_get_count(RIGHT_CH)) / 2, steer };
            fall_out_t fo;
            rc.cal_stage = cal_stage_run; rc.wind_s[0] = atomic_load(&tn->wind_b); rc.wind_s[1] = atomic_load(&tn->wind_f);
            if (rec_mode) recover_step(&rc, &fl, c, &fi, &fo); else fall_step(&fl, c, &fi, &fo);
            if (rec_mode && rc.cal && rc.cal_ready) {        /* a calibration drive just ended: judge it, change that direction's gains */
                rc.cal_ready = 0;
                int k = rc.cal_dir > 0;
                int learn = atomic_load(&tn->cal_learn);
                int st1 = learn && cal_stage_run == 1;                 /* stage 1 tunes the get-up set (never the standstill set) */
                _Atomic double *gp[5] = { st1 ? &tn->kp_g : (k ? &tn->kp_d : &tn->kp_r), st1 ? &tn->ki_g : (k ? &tn->ki_d : &tn->ki_r),
                                          st1 ? &tn->kd_g : (k ? &tn->kd_d : &tn->kd_r), st1 ? &tn->kv_g : (k ? &tn->kv_d : &tn->kv_r),
                                          st1 ? &tn->kv_range_g : (k ? &tn->kv_range_d : &tn->kv_range_r) };
                gainset_t g = { atomic_load(gp[0]), atomic_load(gp[1]), atomic_load(gp[2]), atomic_load(gp[3]), atomic_load(gp[4]) };
                gainset_t used = g;                              /* the gains this drive ran with */
                const cal_stats_t *cs = &rc.cal_st;
                int slot = st1 ? 0 : k;
                double rew = rw_total_stage(&cs->rw, cs->hits, cs->up, cs->cut, cal_stage_run);
                int pass = rw_pass(&cs->rw, cs->hits, cs->up, cs->cut, cal_stage_run);
                double wind_used = k ? atomic_load(&tn->wind_f) : atomic_load(&tn->wind_b);
                int res = CAL_LEARN;
                if (learn) {
                    cal_d[slot].cycles++;
                    rw_es_update(&es[slot], rew, pass);
                    cal_d[slot].clean = pass ? cal_d[slot].clean + 1 : 0;
                    if (cal_d[slot].clean >= RW_PASS_NEEDED && es[slot].n >= RW_REFINE_MIN) { cal_passed[slot] = 1; es[slot].cand = es[slot].best; }
                    if (cal_passed[slot] || es[slot].done) cal_d[slot].done = 1;
                    if (st1) { cal_d[1] = cal_d[0]; cal_passed[1] = cal_passed[0]; }
                    g.kp = es[slot].cand.kp; g.kd = es[slot].cand.kd; g.kv = es[slot].cand.kv;
                    atomic_store(gp[0], g.kp); atomic_store(gp[2], g.kd); atomic_store(gp[3], g.kv);
                    if (!st1) atomic_store(k ? &tn->wind_f : &tn->wind_b, es[slot].cand.wind);
                } else {
                    res = cal_evaluate(&cal_d[k], &g, &rc.cal_st);
                    atomic_store(gp[0], g.kp); atomic_store(gp[2], g.kd);
                    used = g;
                    if (cal_d[k].done) cal_passed[k] = 1;
                }
                double hz = cs->secs > 0.0 ? cs->cross / (2.0 * cs->secs) : 0.0;
                double ground_s = cs->rw.ground;
                if (learn)
                    printf("Calibrate stage %d, drive %s %d: %s, reward %+.2f (net %+.2f rev, touched the limit %d times, on the ground %.1f s%s, peak %.1f deg). "
                           "Ran Kp %.4f Kd %.4f Kv %.4f%s; passes in a row %d/%d. %s Kp %.4f Kd %.4f Kv %.4f%s\n",
                           cal_stage_run, k ? "FORWARD" : "BACK", cal_d[slot].cycles, pass ? "PASS" : "fail", rew, rw_net_rev(&cs->rw), cs->hits, ground_s,
                           cs->cut ? ", CUT SHORT (fell or ran away, also counts in the slow-down)" : "", cs->peak_dev, used.kp, used.kd, used.kv,
                           st1 ? "" : (k ? " slow-down fwd" : " slow-down back"), cal_d[slot].clean, RW_PASS_NEEDED,
                           cal_passed[slot] ? "Passed, keeping" : (es[slot].done ? "Gave up, keeping the best" : "Next:"), g.kp, g.kd, g.kv,
                           cal_passed[slot] ? " (PASSED)" : (es[slot].done ? " (stage NOT passed)" : ""));
                else
                    printf("Calibrate: drive %s %d: threshold touched %d times (forward %d, back %d), swings %.1f/s, peak %.1f deg -> %s. "
                           "Driving %s Kp %.4f Kd %.4f. Clean in a row %d/%d%s\n",
                           k ? "FORWARD" : "BACK", cal_d[k].cycles, cs->hits, cs->hit_fwd, cs->hit_back, hz, cs->peak_dev, cal_result_name(res),
                           k ? "forward" : "backward", g.kp, g.kd, cal_d[k].clean, CAL_CLEAN_NEEDED, cal_d[k].done ? ": DONE" : "");
                if (r->cal) {
                    fprintf(r->cal, "%d,%ld,%s,%d,%d,%d,%d,%.2f,%.2f,%.3f,%s,%.5f,%.5f,%.5f,%.5f,%.2f,%d,%d,%.3f,%.3f,%d,%d,%.2f,%d,%.2f\n", run_no, t_pass - log_t0,
                            k ? "forward" : "backward", cal_d[slot].cycles, cs->hits, cs->hit_fwd, cs->hit_back, hz, cs->peak_dev,
                            cs->n ? cs->err_sum / cs->n : 0.0, learn ? (pass ? "PASS" : "fail") : cal_result_name(res), used.kp, used.ki, used.kd, used.kv, used.kvr,
                            cal_d[slot].clean, cal_d[slot].done, rew, rw_net_rev(&cs->rw), learn ? cal_stage_run : 0, pass, wind_used, cs->cut, ground_s);
                    fflush(r->cal);
                }
                rc.cal_done[0] = cal_d[0].done; rc.cal_done[1] = cal_d[1].done;
                for (int kk2 = 0; kk2 < 2; kk2++) { atomic_store(&tn->cal_clean[kk2], cal_d[kk2].clean); atomic_store(&tn->cal_done[kk2], cal_d[kk2].done); }
                atomic_store(&tn->cal_cycles, cal_d[0].cycles + cal_d[1].cycles); atomic_store(&tn->cal_last_res, res);
                atomic_store(&tn->cal_last_dir, rc.cal_dir); atomic_store(&tn->cal_last_hits, cs->hits);
                atomic_store(&tn->cal_last_hz, hz); atomic_store(&tn->cal_last_peak, cs->peak_dev);
                if (cal_d[0].done && cal_d[1].done) {
                    int ok = cal_passed[0] && cal_passed[1];
                    if (learn && ok && cal_stage_run < 3) {
                        cal_stage_run++;
                        atomic_store(&tn->cal_stage, cal_stage_run);
                        memset(cal_d, 0, sizeof cal_d); cal_passed[0] = cal_passed[1] = 0;
                        rc.cal_done[0] = rc.cal_done[1] = 0; rc.blocked_done = 0;
                        for (int kk2 = 0; kk2 < 2; kk2++) { atomic_store(&tn->cal_clean[kk2], 0); atomic_store(&tn->cal_done[kk2], 0); }
                        cal_stage_setup(tn, es, cal_stage_run, 100u + (unsigned)cal_stage_run);
                        printf("Calibrate: stage passed. On to stage %s.\n", cal_stage_name(cal_stage_run));
                    } else {
                        rc.cal_stop = 1;
                        if (!learn) printf("Calibrate: both directions finished. It ends after this set-down.\n");
                        else if (ok) printf("Calibrate: all 3 stages passed. It ends after this set-down.\n");
                        else printf("Calibrate: stage %d was NOT passed in %d drives; the best gains are kept and the stage stays at %d for the next run. It ends after this set-down.\n",
                                    cal_stage_run, RW_ES_MAX, cal_stage_run);
                    }
                }
            }
            if (rc.caught) {
                rc.caught = 0;
                int kk = rc.cal_dir > 0;
                printf("Calibrate: CAUGHT by hand (pitch %+.1f deg from balance with the motors off). The drive before it is scored as a fall. "
                       "Set it on a wedge to go on.\n", rc.caught_dev);
                if (r->caught) { fprintf(r->caught, "%d,%ld,%s,%d,%.2f\n", run_no, t_pass - log_t0, kk ? "forward" : "backward", cal_d[kk].cycles, rc.caught_dev); fflush(r->caught); }
            }
            if (rc.blocked_done) {
                rc.blocked_done = 0;
                double dv = pitch - c->theta0;
                printf("Calibrate: driving %s is finished, and from the %s wedge it can only drive %s. Put the robot on the %s wedge and press A to continue.\n",
                       dv < 0 ? "forward" : "backward", dv < 0 ? "back" : "forward", dv < 0 ? "forward" : "backward", dv < 0 ? "forward" : "back");
            }
            if (rc.refused) {
                printf("A: not resting still on a wedge (%+.1f deg from the balance angle, %+.0f deg/s). Hold it upright to arm, or let it settle.\n",
                       pitch - c->theta0, rate);
                rc.refused = 0;
            }
            out = fo.co;                                  /* the controller's numbers; the wheel duties are what fall_step decided */
            out.left = fo.left;
            out.right = fo.right;
            live = fo.live;
            if (fo.fell)
                printf("FALL %d: %s at pitch %+.2f (%+.2f from the balance angle), rate %+.0f deg/s, speed %+.0f edges/s -> %s\n",
                       fl.rec.n, fall_reason_name(fl.rec.reason), fl.rec.pitch, fl.rec.pitch - c->theta0, fl.rec.rate, fl.rec.speed,
                       fl.brake_on ? "braking" : "motors cut");
            if (rec_mode) {
                int ph = recover_phase(&rc, &fl);
                atomic_store(&tn->rec_phase, ph); atomic_store(&tn->rec_side, rc.side); atomic_store(&tn->rec_outcome, rc.outcome);
                atomic_store(&tn->rec_ho_rate, rc.ho_rate); atomic_store(&tn->rec_ho_dist, rc.ho_dist);
                atomic_store(&tn->rec_reach, rc.reach > -1e8 ? rc.reach : 0.0); atomic_store(&tn->rec_rest, rc.rest_pitch);
                atomic_store(&tn->rec_pickups, rc.n_pickups); atomic_store(&tn->rec_good, rc.n_good);
                atomic_store(&tn->rec_tries_left, rc.tries_left); atomic_store(&tn->rec_n_retries, rc.n_retries);
                if (ph != last_rec_phase) {
                    if (ph == RP_PARKED) printf("Parked (motors off), %+.1f deg from the balance angle. A: get up.\n", pitch - c->theta0);
                    else if (ph == RP_SETDOWN) printf("Setting down on the %s wedge\n", rc.sd_side < 0 ? "BACK" : "FORWARD");
                    else if (ph == RP_DRIVE && rc.cal) printf("Calibrate: driving %s straight off the %s wedge for %.0f s (falls ignored until then)\n", rc.cal_dir > 0 ? "FORWARD" : "BACK", rc.side < 0 ? "back" : "forward", rc.drive_ms / 1000.0);
                    else if (ph == RP_STOP) printf("Calibrate: slowing to a stop, then setting down on the %s wedge\n", rc.cal_dir > 0 ? "FORWARD" : "BACK");
                    else if (ph == RP_DRIVE && rc.cont) printf("Up: the sticks drive (pickups %d, up %d)\n", rc.n_pickups, rc.n_good);
                    else if (ph == RP_COUNTDOWN) printf("Recover: on the %s wedge at %+.2f deg. Hands off.\n", rc.side < 0 ? "BACK" : "FORWARD", rc.rest_pitch);
                    else if (ph == RP_CATCH) printf("Recover: handover after %ld ms at %.1f deg to go, %.0f deg/s toward balance, wheel speed %+.0f\n",
                                                    rc.burst_ms_used, rc.ho_dist, rc.ho_rate, rc.ho_speed);
                    else printf("Recover: %s\n", recover_phase_name(ph));
                    last_rec_phase = ph;
                }
                if (rc.finished && rc.outcome == RO_SUCCESS && rc.cal) {
                    printf("Calibrate: DONE. Both driving sets are set (the best reward found, or %d clean drives in a row with the old rule); the values are in the window.\n", CAL_CLEAN_NEEDED);
                    end_run(r, END_RECOVER);
                    run_active = 0;
                    live = 0;
                    out.left = out.right = 0.0;
                } else if (rc.finished && rc.outcome == RO_SUCCESS) {
                    printf("Recover: SUCCESS, went %s from the %s wedge, reached %.1f deg past balance.\n", rc.side < 0 ? "forward" : "back",
                           rc.side < 0 ? "back" : "forward", rc.reach);
                    end_run(r, END_RECOVER);
                    run_active = 0;
                    live = 0;
                    out.left = out.right = 0.0;
                }
            }
            if (fo.done || fo.imu_bad) {
                const fall_rec_t *fr = &fl.rec;
                if (fo.done) {
                    printf("  motors OFF: brake %s after %ld ms, wheel turned %ld edges, peak %.2f deg from the balance angle\n",
                           fall_brake_name(fr->brake_end), fr->brake_ms, fr->travel, fr->peak_dev);
                    if (r->falls) {
                        fprintf(r->falls, "%d,%d,%s,%ld,%.3f,%.3f,%.3f,%.1f,%.1f,%.3f,%s,%ld,%ld,%.3f,%.3f,%.3f,%.2f,%d,%.6f,%.3f", run_no, fr->n,
                                fall_reason_name(fr->reason), fr->t_ms - log_t0, fr->balanced_s, fr->pitch, fr->pitch - c->theta0, fr->rate,
                                fr->speed, fr->duty, fall_brake_name(fr->brake_end), fr->brake_ms, fr->travel, fr->peak_dev, fr->pitch_end,
                                c->theta0, fl.fall_deg, fl.brake_on, fl.k_brake, fl.brake_max);
                        /* the row continues: the settings in force at this fall */
                        int sd = rc.side ? rc.side : rc.last_side;
                        rec_pick_t pk = recover_pick(&rc, sd);        /* the get-up values of the wedge this attempt started on */
                        fprintf(r->falls, ",%d,%.2f,%.3f,%.4f,%.0f,%.2f,%.5f,%.5f,%.5f,%.5f,%.5f,%.2f,%d,%s\n", run_mode, fl.max_lean, pk.kick_min, pk.kb,
                                pk.accel, pk.lead, pk.kd_catch, c->kp, c->ki, c->kd, c->kv, c->kv_range, rc.tries_left,
                                sd < 0 ? "back" : (sd > 0 ? "forward" : "-"));
                        fflush(r->falls);
                    }
                    atomic_store(&tn->fall_n, fr->n);
                    atomic_store(&tn->fall_reason, fr->reason);
                    atomic_store(&tn->fall_brake_end, fr->brake_end);
                    atomic_store(&tn->fall_pitch, fr->pitch);
                    atomic_store(&tn->fall_dev, fr->pitch - c->theta0);
                    atomic_store(&tn->fall_rate, fr->rate);
                    atomic_store(&tn->fall_brake_ms, (double)fr->brake_ms);
                    atomic_store(&tn->fall_travel, (double)fr->travel);
                } else {
                    printf("  IMU read failed: motors off\n");
                }
                if (!fo.imu_bad && rc.state == RS_WAIT && !rc.finished) {   /* parked (drive mode) or retrying: the run goes on */
                    if (rc.retried) printf("  RETRY %d of %d: %s\n", rc.retries - rc.tries_left, rc.retries,
                                           rc.cont ? "gets up again once it is still on the wedge" : "waits until it is still on a wedge, then counts down");
                    else printf("  parked: A gets it up\n");
                } else {
                    end_run(r, END_FALL);
                    run_active = 0;
                    live = 0;
                }
            }
        } else if (run_active) {
            live = ctrl_update(c, &in, &out);
        } else {                                  /* tuning window, no run: motors off, nothing logged */
            memset(&out, 0, sizeof out);
            out.pitch_target = c->theta0;
            out.error = out.pitch_target - pitch;
        }
        if (live && !was_live) printf("Motors LIVE\n");
        if (tn && live && run_active && run_mode == MODE_FREE) zero_cal = 1;   /* balanced in Free balance this launch: the balance angle is set */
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
            double secs = (run_mode == MODE_RECOVER || rc.cont) ? 0.0 : atomic_load(&tn->run_secs);   /* a recovery ends on its own; hold + drive runs until Stop */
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
            atomic_store(&tn->kv_scale_now, c->kv_scale);
            atomic_store(&tn->integral_now, c->integral);
            atomic_store(&tn->left, (double)l);
            atomic_store(&tn->right, (double)rr);
            atomic_store(&tn->trip_reason, c->block_rest_ms >= BLOCK_REST_MS ? 2 : 1);
            atomic_store(&tn->state, !run_active ? 4 : (c->tripped ? 3 : ((guard && fl.state == FS_BRAKE) ? 5 : ((rec_mode && !rc.finished) ? 6 : (live ? 2 : (c->armed ? 1 : 0))))));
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
            fprintf(r->log, "%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", t_ms - log_t0, c->speed_cmd,
                    speed, pitch, out.pitch_target, out.error, out.pid_output, (double)l, (double)rr, steer);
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
    double kp = KP, ki = KI, kd = KD, kv = KV, kff = KFF;
    int drive = 0, gui = 0, no_deadband = 0, theta0_given = 0;
    double theta0 = THETA0_DEG;
    double typed_zero = 0.0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--cal") == 0) cal = 1;
        else if (strcmp(argv[i], "--cal-balance") == 0) cal_bal = 1;
        else if (strcmp(argv[i], "--drive") == 0) drive = 1;
        else if (strcmp(argv[i], "--gui") == 0) gui = 1;
        else if (strcmp(argv[i], "--no-deadband") == 0) no_deadband = 1;
        else if (strcmp(argv[i], "--theta0") == 0 && i + 1 < argc) { theta0 = atof(argv[++i]); theta0_given = 1; }
        else if (strcmp(argv[i], "--kv") == 0 && i + 1 < argc) kv = atof(argv[++i]);
        else if (strcmp(argv[i], "--kff") == 0 && i + 1 < argc) kff = atof(argv[++i]);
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

    if (gui && !getenv("DISPLAY")) {
        /* Started from SSH (or sudo without -E): no DISPLAY. Use the Jetson's own screen: the newest X socket, with the
         * login session's Xauthority of the user who ran sudo (the file is theirs, root can read it). */
        char best[16] = "";
        DIR *xd = opendir("/tmp/.X11-unix");
        for (struct dirent *e; xd && (e = readdir(xd)); )
            if (e->d_name[0] == 'X' && strlen(e->d_name) < 8 && (!best[0] || strcmp(e->d_name, best) > 0)) snprintf(best, sizeof best, "%s", e->d_name);
        if (xd) closedir(xd);
        if (best[0]) {
            char disp[24], xa[128];
            snprintf(disp, sizeof disp, ":%s", best + 1);
            setenv("DISPLAY", disp, 1);
            unsetenv("WAYLAND_DISPLAY");
            setenv("GDK_BACKEND", "x11", 1);
            const char *su = getenv("SUDO_UID");
            snprintf(xa, sizeof xa, "/run/user/%s/gdm/Xauthority", su ? su : "1000");
            if (!getenv("XAUTHORITY") && access(xa, R_OK) == 0) setenv("XAUTHORITY", xa, 1);
            printf("No DISPLAY set: using the Jetson's screen %s\n", disp);
        }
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
    mkdir("runs", 0775);                 /* run logs go in lab_07/runs/ (exists already: harmless error) */
    snprintf(fname, sizeof fname, "runs/lab07_%s_th%g_kp%g_ki%g_kd%g%s%s.csv", stamp, theta0, kp, ki, kd, drive ? "_drive" : "", gui ? "_gui" : "");
    snprintf(cname, sizeof cname, "runs/lab07_%s%s_changes.csv", stamp, gui ? "_gui" : "");
    /* Console run: one log for the whole run. Tuning window: no session log; every Start opens its own file. */
    FILE *log = gui ? NULL : fopen(fname, "w");
    if (!gui) {
        if (!log) { perror(fname); shutdown_hw(); return 1; }
        fprintf(log, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm,target_turn\n");
    }
    FILE *changes = gui ? fopen(cname, "w") : NULL;
    if (gui) {
        if (!changes) { perror(cname); shutdown_hw(); return 1; }
        fprintf(changes, "time_ms,theta0_deg,kp,ki,kd,kv,mode,deadband,speed_value_edges_per_s,deadband_duty,max_duty,kv_range,kp_drive,ki_drive,kd_drive,kv_drive,kv_range_drive\n");
        fprintf(changes, "0,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d,%.0f,%.4f,%.3f,%.2f,%.5f,%.5f,%.5f,%.5f,%.2f\n", theta0, kp, ki, kd, kv, drive ? MODE_DRIVE : MODE_FREE, !no_deadband, 0.0, DEADBAND_DUTY, MAX_DUTY, PITCH_TARGET_RANGE,
                kp, ki, kd, kv, PITCH_TARGET_RANGE);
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
    char fsname[200];
    snprintf(fsname, sizeof fsname, "runs/lab07_%s_gui_falls.csv", stamp);
    run.falls = gui ? fopen(fsname, "w") : NULL;
    snprintf(fsname, sizeof fsname, "runs/lab07_%s_gui_caldrive.csv", stamp);
    run.cal = gui ? fopen(fsname, "w") : NULL;
    snprintf(fsname, sizeof fsname, "runs/lab07_%s_gui_caught.csv", stamp);
    run.caught = gui ? fopen(fsname, "w") : NULL;
    if (run.caught) fprintf(run.caught, "run,t_ms,last_drive_direction,last_drive_cycle,dev_when_caught_deg\n");
    if (run.cal)
        fprintf(run.cal, "run,t_ms,direction,cycle,hits,hit_fwd,hit_back,swings_hz,peak_dev_deg,mean_err_deg,result,kp,ki,kd,kv,kv_range,clean_in_row,done,reward,net_rev,stage,pass,wind_s,cut,ground_s\n");
    if (run.falls)
        fprintf(run.falls, "run,fall,reason,t_ms,balanced_s,pitch_deg,dev_from_theta0_deg,rate_dps,speed,duty,brake_end,brake_ms,travel_edges,"
                           "peak_dev_deg,pitch_end_deg,theta0,fall_deg,brake_on,brake_k,brake_max,"
                           "mode,max_lean,rec_kick,rec_kb,rec_accel,rec_lead,rec_kd_catch,kp,ki,kd,kv,kv_range_used,tries_left_after,wedge\n");
    run.log = log; run.changes = changes; run.pitch_zero = pitch_zero; run.drive = drive;
    ctrl_init(&run.c);
    ctrl_set_stops(&run.c, stops[0], stops[1]);
    if (gui) run.c.use_stops = 0;     /* tuning window: the wedges replace the stopper, so the stops (kept in pitch_zero.txt) do not limit anything */
    run.c.kp = kp; run.c.ki = ki; run.c.kd = kd; run.c.kv = kv; run.c.kff = kff; run.c.theta0 = theta0;
    run.c.deadband_on = !no_deadband;
    printf("Angle %g deg, Kp %g, Ki %g, Kd %g, Kv %g. %s\n", theta0, kp, ki, kd, kv,
           drive ? "Sticks ON." : "Balance in place only: sticks are ignored (add --drive to use them).");

    /* Allowed balance angles: inside half the cutoff, and outside the "resting on a stop" zone. */
    double lo = -0.5 * CUT_BACK_DEG, hi = 0.5 * CUT_FWD_DEG;
    if (gui) {                                    /* tuning window: the balance angle slider spans +/-GUI_THETA0_RANGE in 0.1 deg steps */
        lo = -GUI_THETA0_RANGE; hi = GUI_THETA0_RANGE;
        if (!theta0_given) { theta0 = 0.0; run.c.theta0 = 0.0; }     /* start at the calibrated balance point */
    }
    if (run.c.stops_valid && run.c.use_stops) {
        double sh = run.c.stop_fwd > run.c.stop_back ? run.c.stop_fwd : run.c.stop_back;
        double sl = run.c.stop_fwd > run.c.stop_back ? run.c.stop_back : run.c.stop_fwd;
        if (sl + NEAR_BLOCK_DEG > lo) lo = sl + NEAR_BLOCK_DEG;
        if (sh - NEAR_BLOCK_DEG < hi) hi = sh - NEAR_BLOCK_DEG;
    }
    double theta0_def = gui ? 0.0 : THETA0_DEG;
    if (theta0_def < lo || theta0_def > hi) theta0_def = (0.0 >= lo && 0.0 <= hi) ? 0.0 : (theta0_def < lo ? lo : hi);
    if (!theta0_given && (theta0 < lo || theta0 > hi)) {
        /* The saved zero moved (a new calibration), so the built-in balance angle no longer fits: start from the calibrated point. */
        printf("Built-in balance angle %+.2f deg is outside the allowed range %.2f to %.2f for this zero; starting at %+.2f deg.\n",
               theta0, lo, hi, theta0_def);
        theta0 = theta0_def;
        run.c.theta0 = theta0;
    }
    if (theta0 < lo || theta0 > hi) {
        fprintf(stderr, "--theta0 %g is outside the allowed range %.2f to %.2f deg (it must stay %.1f deg away from the block stops "
                "and inside half the cutoff). Nothing was started.\n", theta0, lo, hi, NEAR_BLOCK_DEG);
        if (log) fclose(log);
        if (changes) fclose(changes);
        if (run.falls) fclose(run.falls);
        if (run.cal) fclose(run.cal);
        if (run.caught) fclose(run.caught);
        shutdown_hw();
        return 1;
    }

    if (gui) {
        static tune_t tn;
        tn.theta0_min = lo; tn.theta0_max = hi;
        tn.d_rec_kick = REC_KICK_MIN; atomic_store(&tn.rec_kick, REC_KICK_MIN);
        tn.d_rec_kb = REC_KB; tn.d_rec_accel = REC_ACCEL; tn.d_rec_lead = REC_LEAD_DEG; tn.d_rec_kdc = REC_KD_CATCH;
        tn.d_rec_drive_speed = REC_DRIVE_SPEED; tn.d_rec_drive_s = REC_DRIVE_S;
        atomic_store(&tn.rec_kb, REC_KB); atomic_store(&tn.rec_accel, REC_ACCEL); atomic_store(&tn.rec_lead, REC_LEAD_DEG);
        atomic_store(&tn.rec_kdc, REC_KD_CATCH); atomic_store(&tn.rec_drive_speed, REC_DRIVE_SPEED); atomic_store(&tn.rec_drive_s, REC_DRIVE_S);
        tn.d_rec_kick_b = REC_KICK_MIN; tn.d_rec_kb_b = REC_KB; tn.d_rec_accel_b = REC_ACCEL_BACK; tn.d_rec_lead_b = REC_LEAD_DEG; tn.d_rec_kdc_b = REC_KD_CATCH;
        atomic_store(&tn.rec_kick_b, REC_KICK_MIN); atomic_store(&tn.rec_kb_b, REC_KB); atomic_store(&tn.rec_accel_b, REC_ACCEL_BACK);
        atomic_store(&tn.rec_lead_b, REC_LEAD_DEG); atomic_store(&tn.rec_kdc_b, REC_KD_CATCH);
        tn.d_fall_deg = FALL_DEG_DEF; tn.d_stop_margin = FALL_STOP_MARGIN; tn.d_brake_mult = BRAKE_MULT; tn.d_brake_max = BRAKE_MAX_DUTY;
        atomic_store(&tn.fall_on, 1); atomic_store(&tn.brake_on, 1); atomic_store(&tn.drive_brake, 1); atomic_store(&tn.cal_learn, 1); atomic_store(&tn.cal_stage, 1); atomic_store(&tn.wind_f, RW_WIND0); atomic_store(&tn.wind_b, RW_WIND0);
        atomic_store(&tn.fall_deg, FALL_DEG_DEF); atomic_store(&tn.stop_margin, FALL_STOP_MARGIN);
        atomic_store(&tn.brake_mult, BRAKE_MULT); atomic_store(&tn.brake_max, BRAKE_MAX_DUTY);
        tn.d_theta0 = theta0_def; tn.d_kp = KP; tn.d_ki = KI; tn.d_kd = KD; tn.d_kv = KV; tn.d_deadband = DEADBAND_DUTY; tn.d_max_duty = MAX_DUTY; tn.d_kv_range = PITCH_TARGET_RANGE;
        atomic_store(&tn.theta0, theta0); atomic_store(&tn.kp, kp); atomic_store(&tn.ki, ki);
        atomic_store(&tn.kd, kd); atomic_store(&tn.kv, kv);
        atomic_store(&tn.speed_value, 0.0);
        atomic_store(&tn.run_secs, 60.0);                       /* a run lasts 60 s of live time unless changed in the window */
        atomic_store(&tn.mode, drive ? MODE_DRIVE : MODE_FREE);  /* free balance unless started with --drive */
        atomic_store(&tn.deadband_on, !no_deadband);
        atomic_store(&tn.deadband_duty, DEADBAND_DUTY);
        atomic_store(&tn.max_duty, MAX_DUTY);
        atomic_store(&tn.kv_range, PITCH_TARGET_RANGE);
        tn.d_i_reset = 0.0; atomic_store(&tn.i_reset, 0.0);
        tn.d_i_decay_s = 0.0; atomic_store(&tn.i_decay_s, 0.0); tn.d_kv_damp_rate = 0.0; atomic_store(&tn.kv_damp_rate, 0.0);
        atomic_store(&tn.kv_scale_now, 1.0); atomic_store(&tn.integral_now, 0.0);
        tn.d_kv_thresh = OUTER_THRESHOLD_DEFAULT; atomic_store(&tn.kv_thresh, OUTER_THRESHOLD_DEFAULT);
        tn.d_kff = KFF; atomic_store(&tn.kff, kff);              /* --kff sets the start; the saved window value overrides it */
        tn.d_kp_d = KP; tn.d_ki_d = KI; tn.d_kd_d = KD; tn.d_kv_d = KV; tn.d_kv_range_d = PITCH_TARGET_RANGE;
        tn.d_kp_g = KP; tn.d_ki_g = KI; tn.d_kd_g = KD; tn.d_kv_g = KV; tn.d_kv_range_g = PITCH_TARGET_RANGE;
        atomic_store(&tn.kp_g, kp); atomic_store(&tn.ki_g, ki); atomic_store(&tn.kd_g, kd); atomic_store(&tn.kv_g, kv); atomic_store(&tn.kv_range_g, PITCH_TARGET_RANGE);
        atomic_store(&tn.kp_d, kp); atomic_store(&tn.ki_d, ki); atomic_store(&tn.kd_d, kd); atomic_store(&tn.kv_d, kv);
        atomic_store(&tn.kv_range_d, PITCH_TARGET_RANGE);
        atomic_store(&tn.kp_r, kp); atomic_store(&tn.ki_r, ki); atomic_store(&tn.kd_r, kd); atomic_store(&tn.kv_r, kv);
        atomic_store(&tn.kv_range_r, PITCH_TARGET_RANGE);
        tn.d_cal_drive_s = REC_CAL_DRIVE_S; atomic_store(&tn.cal_drive_s, REC_CAL_DRIVE_S);
        tn.d_rec_retries = REC_RETRIES; atomic_store(&tn.rec_retries, (double)REC_RETRIES);
        snprintf(tn.settings_path, sizeof tn.settings_path, "%s", zero_path);
        {   /* the window's settings file sits next to pitch_zero.txt (next to the program) */
            char *sl = strrchr(tn.settings_path, '/');
            snprintf(sl ? sl + 1 : tn.settings_path, sizeof tn.settings_path - (sl ? (size_t)(sl + 1 - tn.settings_path) : 0), "%s", "lab07_settings.txt");
        }
        tn.d_max_lean = FALL_MAX_LEAN; atomic_store(&tn.max_lean, FALL_MAX_LEAN);
        tn.d_setdown_deg = REC_SETDOWN_DEG; atomic_store(&tn.setdown_deg, REC_SETDOWN_DEG);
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
    if (run.falls) fclose(run.falls);
    shutdown_hw();

    if (run.err) { fprintf(stderr, "Stopped: %s.%s%s\n", run.err, gui ? "" : " Log closed: ", gui ? "" : fname); return 1; }
    if (gui) printf("Exit.\n"); else printf("Exit. Log closed: %s\n", fname);
    return 0;
}
