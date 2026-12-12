/*
 * Fall test, step 1: fall detection and braking. No gamepad. See fall_ctrl.h for the states.
 *
 *   make fall_test && sudo ./fall_test
 *
 * Hold the robot near the balance angle; the motors go live after ARM_HOLD_MS. It balances with the Lab 07 PID
 * (speed command 0). Push it over: as soon as it is past the fall angle (or near a wedge, or the PID sits at the
 * ceiling, or the wheels run away) the PID is dropped and the brake (a speed loop to zero wheel speed) stops the
 * wheels, then the motors go off. Stand it back up and it arms again. Ctrl-C ends the test.
 *
 * Zeroing the balance angle (motors off only):
 *   --zero-each-run   before every arm (the start and after every fall) it waits: hold the robot at its balance
 *                     point, still, and press Enter. 3 s of pitch are averaged and saved as the zero (same as the
 *                     tuning window's Calibrate button: the block stops keep their place, theta0 is kept on top).
 *   z + Enter         same, once, whenever the motors are off.
 *   Calibration from lab07 (--cal, --cal-balance, --zero) still works: both programs use pitch_zero.txt.
 *
 * Options (defaults in balance_ctrl.h and fall_ctrl.h):
 *   --theta0 D --kp X --ki X --kd X --kv X      balance controller, as in lab07
 *   --fall-deg D      fall angle from theta0 (5)          --stop-margin D   deg short of a wedge (2)
 *   --sat-ms N        ms at the duty ceiling (250)        --run-speed S --run-ms N   runaway (2500 edges/s, 500 ms)
 *   --no-brake        cut the motors at the fall (coast), for comparison
 *   --brake-k K       brake duty per edges/s (1.5/Km)     --brake-max D   brake duty limit (0.40)
 *   --brake-ms N      longest brake (800)                 --falls N       end after N falls
 *
 * Logs in runs/: lab07_fall_<time>_....csv (one row every 20 ms: the handout columns plus state, fall reason,
 * pitch rate, brake duty, encoder count) and lab07_fall_<time>_falls.csv (one row per fall).
 */
#define _POSIX_C_SOURCE 200809L
#include <sys/stat.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "fall_ctrl.h"
#include "encoder.h"
#include "imu.h"
#include "pwm.h"

#define LOOP_NS        ((long)(ROBOT_LOOP_PERIOD_S * 1e9 + 0.5))
#define LOG_MS         ROBOT_LOG_PERIOD_MS
#define LEFT_CH        ROBOT_LEFT_CH
#define RIGHT_CH       ROBOT_RIGHT_CH
#define FEEDBACK_ENC   ROBOT_FEEDBACK_ENC
#define PITCH_UPRIGHT  ROBOT_PITCH_RAW_UPRIGHT_DEG
#define RATE_WINDOW_STEPS ROBOT_RATE_WINDOW_STEPS
#define RATE_FILTER    ROBOT_RATE_FILTER
#define ZERO_NAME      "pitch_zero.txt"
#define ZERO_MS        3000      /* zeroing: average this long ... */
#define ZERO_MAX_MOVE  2.0       /* ... and refuse it if the pitch moved more than this (deg), as the tuning window does */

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

static void find_zero_path(void)       /* next to the program, as lab07 does */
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

/* pitch_zero.txt: zero, forward stop raw, back stop raw (raw IMU frame; stops may be nan). */
static double load_zero(double *f_raw, double *b_raw)
{
    double zero, f, b;
    *f_raw = STOP_FWD_RAW_DEG;
    *b_raw = STOP_BACK_RAW_DEG;
    FILE *z = fopen(zero_path, "r");
    if (z && fscanf(z, "%lf %lf %lf", &zero, &f, &b) == 3 && isfinite(zero)) {
        fclose(z);
        *f_raw = f; *b_raw = b;
        printf("Pitch zero %+.3f deg from %s\n", zero, zero_path);
        return zero;
    }
    if (z) fclose(z);
    printf("Pitch zero %+.3f deg (default; no %s)\n", PITCH_ZERO_DEFAULT_DEG, zero_path);
    return PITCH_ZERO_DEFAULT_DEG;
}

static void save_zero(double zero, double f_raw, double b_raw)
{
    FILE *z = fopen(zero_path, "w");
    if (!z) { perror(zero_path); return; }
    if (isfinite(f_raw) && isfinite(b_raw)) fprintf(z, "%.4f %.4f %.4f\n", zero, f_raw, b_raw);
    else fprintf(z, "%.4f nan nan\n", zero);
    fclose(z);
    printf("Saved zero %+.3f deg to %s\n", zero, zero_path);
}

static void motors_off(void)
{
    pwm_set_duty(LEFT_CH, 0.0f);
    pwm_set_duty(RIGHT_CH, 0.0f);
}

/* One line from the terminal, if one was typed (stdin is non-blocking). Returns 1 and the first character. */
static int read_key(char *ch)
{
    char buf[64];
    ssize_t n = read(STDIN_FILENO, buf, sizeof buf);
    if (n <= 0) return 0;
    *ch = buf[0];
    return 1;
}

int main(int argc, char **argv)
{
    ctrl_t c;
    fall_t f;
    ctrl_init(&c);
    fall_init(&f);
    int zero_each = 0, max_falls = 0;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        int more = i + 1 < argc;
        if (!strcmp(a, "--zero-each-run")) zero_each = 1;
        else if (!strcmp(a, "--no-brake")) f.brake_on = 0;
        else if (more && !strcmp(a, "--theta0")) c.theta0 = atof(argv[++i]);
        else if (more && !strcmp(a, "--kp")) c.kp = atof(argv[++i]);
        else if (more && !strcmp(a, "--ki")) c.ki = atof(argv[++i]);
        else if (more && !strcmp(a, "--kd")) c.kd = atof(argv[++i]);
        else if (more && !strcmp(a, "--kv")) c.kv = atof(argv[++i]);
        else if (more && !strcmp(a, "--fall-deg")) f.fall_deg = atof(argv[++i]);
        else if (more && !strcmp(a, "--stop-margin")) f.stop_margin = atof(argv[++i]);
        else if (more && !strcmp(a, "--sat-ms")) f.sat_ms = atoi(argv[++i]);
        else if (more && !strcmp(a, "--run-speed")) f.run_speed = atof(argv[++i]);
        else if (more && !strcmp(a, "--run-ms")) f.run_ms = atoi(argv[++i]);
        else if (more && !strcmp(a, "--brake-k")) f.k_brake = atof(argv[++i]);
        else if (more && !strcmp(a, "--brake-max")) f.brake_max = atof(argv[++i]);
        else if (more && !strcmp(a, "--brake-ms")) f.brake_max_ms = atoi(argv[++i]);
        else if (more && !strcmp(a, "--falls")) max_falls = atoi(argv[++i]);
        else { fprintf(stderr, "unknown option %s (see the top of fall_main.c)\n", a); return 1; }
    }
    if (f.brake_max > ROBOT_HANDOUT_MAX_DUTY) f.brake_max = ROBOT_HANDOUT_MAX_DUTY;
    if (f.fall_deg <= ARM_BAND_DEG) { fprintf(stderr, "--fall-deg must be above the arming band (%.1f deg)\n", ARM_BAND_DEG); return 1; }

    find_zero_path();
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (pwm_init() != 0 || enc_init() != 0 || imu_init() != 0) {
        fprintf(stderr, "init failed (need sudo for sysfs/GPIO/I2C?)\n");
        return 1;
    }
    motors_off();

    double f_raw, b_raw;
    double zero = load_zero(&f_raw, &b_raw);
    ctrl_set_stops(&c, f_raw - zero, b_raw - zero);
    if (c.stops_valid) printf("Stops %+.2f / %+.2f deg from the zero: STOP falls at %+.2f / %+.2f\n", c.stop_fwd, c.stop_back,
                              c.stop_fwd - f.stop_margin, c.stop_back + f.stop_margin);
    else printf("No stops saved: only the angle, ceiling and runaway checks.\n");
    if (c.stops_valid && (c.theta0 + ARM_BAND_DEG >= c.stop_fwd - f.stop_margin || c.theta0 - ARM_BAND_DEG <= c.stop_back + f.stop_margin)) {
        fprintf(stderr, "theta0 %+.2f is too close to a stop: it would count as fallen while arming. Nothing was started.\n", c.theta0);
        motors_off(); pwm_cleanup(); enc_cleanup(); imu_cleanup();
        return 1;
    }

    char stamp[32], fname[200], sname[200];
    time_t wall = time(NULL);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&wall));
    mkdir("runs", 0775);
    snprintf(fname, sizeof fname, "runs/lab07_fall_%s_th%g_kp%g_ki%g_kd%g_kv%g_fd%g_%s.csv", stamp, c.theta0, c.kp, c.ki, c.kd, c.kv,
             f.fall_deg, f.brake_on ? "brake" : "nobrake");
    snprintf(sname, sizeof sname, "runs/lab07_fall_%s_falls.csv", stamp);
    FILE *log = fopen(fname, "w"), *sum = fopen(sname, "w");
    if (!log || !sum) { perror("runs/lab07_fall_*"); if (log) fclose(log); if (sum) fclose(sum); motors_off(); pwm_cleanup(); enc_cleanup(); imu_cleanup(); return 1; }
    fprintf(log, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm,"
                 "state,fall_reason,pitch_rate_dps,brake_duty,enc_count,pitch_zero\n");
    fprintf(sum, "fall,reason,t_ms,balanced_s,pitch_deg,dev_from_theta0_deg,rate_dps,speed,duty,brake_end,brake_ms,travel_edges,"
                 "peak_dev_deg,pitch_end_deg,theta0,fall_deg,brake_on,brake_k,brake_max\n");

    printf("theta0 %+.2f  Kp %g Ki %g Kd %g Kv %g | fall %.1f deg, stop margin %.1f, ceiling %d ms, runaway %.0f edges/s %d ms | brake %s",
           c.theta0, c.kp, c.ki, c.kd, c.kv, f.fall_deg, f.stop_margin, f.sat_ms, f.run_speed, f.run_ms, f.brake_on ? "ON" : "OFF");
    if (f.brake_on) printf(" (k %.6f, max %.2f, %d ms)", f.k_brake, f.brake_max, f.brake_max_ms);
    printf("\nLog %s\nFalls %s\nCtrl-C ends the test. z + Enter re-zeroes while the motors are off.\n", fname, sname);

    fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);

    const char *err = NULL;
    double pitch = wrap180(PITCH_UPRIGHT - get_imu_pitch()) - zero, pitch_at_window = pitch, rate = 0.0;
    int window_count = 0;
    int need_zero = zero_each, zeroing = 0, prompted = 0;
    long zero_t0 = 0;
    double z_sum = 0.0, z_lo = 1e9, z_hi = -1e9; long z_n = 0;
    int last_state = -1;

    struct timespec start, next;
    clock_gettime(CLOCK_MONOTONIC, &start);
    next = start;
    long next_log_ms = LOG_MS, next_status_ms = 0;

    while (running) {
        long t = elapsed_ms(&start);
        int motors_may_run = !(f.state == FS_WAIT_ARM || f.state == FS_OFF) ;

        /* Measurements */
        double raw = wrap180(PITCH_UPRIGHT - get_imu_pitch());
        pitch = raw - zero;
        if (++window_count >= RATE_WINDOW_STEPS) {
            double rt = (pitch - pitch_at_window) / (RATE_WINDOW_STEPS * LOOP_MS_DT);
            rate += RATE_FILTER * (rt - rate);
            pitch_at_window = pitch;
            window_count = 0;
        }
        double speed = enc_get_speed(FEEDBACK_ENC);
        long count = enc_get_count(FEEDBACK_ENC);

        /* Terminal: Enter starts a zeroing while the motors are off (ignored while they run). */
        char key;
        if (read_key(&key) && !motors_may_run && !zeroing && (need_zero || key == 'z' || key == 'Z')) {
            zeroing = 1; zero_t0 = t; z_sum = 0.0; z_n = 0; z_lo = 1e9; z_hi = -1e9;
            printf("Zeroing: keep the robot still at its balance point for %d s...\n", ZERO_MS / 1000);
        }
        if (need_zero && !zeroing && !prompted && !motors_may_run) {
            printf("Hold the robot at its balance point, still, and press Enter to zero it.\n");
            prompted = 1;
        }

        fall_out_t o;
        fall_in_t in = { t, pitch, rate, speed, count, 0.0 };
        if (zeroing || (need_zero && !motors_may_run)) {
            /* Motors off and the controller is not stepped, so it cannot arm while it is being held for the zero. */
            memset(&o, 0, sizeof o);
            o.co.pitch_target = c.theta0;
            o.co.error = c.theta0 - pitch;
            if (zeroing) {
                z_sum += raw; z_n++;
                if (raw < z_lo) z_lo = raw;
                if (raw > z_hi) z_hi = raw;
                if (t - zero_t0 >= ZERO_MS) {
                    zeroing = 0;
                    if (z_hi - z_lo > ZERO_MAX_MOVE) {
                        printf("Zero refused: the robot moved %.2f deg. Press Enter to try again.\n", z_hi - z_lo);
                        prompted = 1;
                    } else {
                        zero = z_sum / z_n;
                        ctrl_set_stops(&c, f_raw - zero, b_raw - zero);   /* the stops stay where they are (raw frame) */
                        save_zero(zero, f_raw, b_raw);
                        pitch = raw - zero; pitch_at_window = pitch; rate = 0.0; window_count = 0;
                        ctrl_rearm(&c);                                  /* the arming hold starts now */
                        need_zero = 0; prompted = 0;
                        printf("Zero %+.3f deg (moved %.2f). Keep holding it near %+.1f deg: it arms in %d ms.\n",
                               zero, z_hi - z_lo, c.theta0, ARM_HOLD_MS);
                    }
                }
            }
        } else {
            fall_step(&f, &c, &in, &o);
        }

        if (o.imu_bad) { err = "IMU read failed"; motors_off(); break; }
        if (pwm_set_duty(LEFT_CH, (float)o.left) < 0 || pwm_set_duty(RIGHT_CH, (float)o.right) < 0) {
            err = "pwm_set_duty failed";
            break;
        }

        if (f.state != last_state) {
            if (f.state == FS_BALANCE) printf("t %6.1f s  LIVE: balancing (fall %d next)\n", t / 1000.0, f.n_falls + 1);
            last_state = f.state;
        }
        if (o.fell)
            printf("t %6.1f s  FALL %d: %s at pitch %+.2f (%+.2f from theta0), rate %+.0f deg/s, speed %+.0f, duty %+.2f -> %s\n",
                   t / 1000.0, f.rec.n, fall_reason_name(f.rec.reason), f.rec.pitch, f.rec.pitch - c.theta0, f.rec.rate,
                   f.rec.speed, f.rec.duty, f.brake_on ? "BRAKE" : "motors cut");
        if (o.done) {
            const fall_rec_t *r = &f.rec;
            printf("            motors OFF: brake %s after %ld ms, wheel turned %ld edges, peak %.2f deg from theta0, now at %+.2f. "
                   "Stand it up to arm again.\n", fall_brake_name(r->brake_end), r->brake_ms, r->travel, r->peak_dev, r->pitch_end);
            fprintf(sum, "%d,%s,%ld,%.3f,%.3f,%.3f,%.1f,%.1f,%.3f,%s,%ld,%ld,%.3f,%.3f,%.3f,%.2f,%d,%.6f,%.3f\n", r->n,
                    fall_reason_name(r->reason), r->t_ms, r->balanced_s, r->pitch, r->pitch - c.theta0, r->rate, r->speed, r->duty,
                    fall_brake_name(r->brake_end), r->brake_ms, r->travel, r->peak_dev, r->pitch_end, c.theta0, f.fall_deg,
                    f.brake_on, f.k_brake, f.brake_max);
            fflush(sum);
            if (zero_each) need_zero = 1;
            if (max_falls > 0 && f.n_falls >= max_falls) { printf("%d falls done.\n", max_falls); running = 0; }
        }

        if (t >= next_status_ms) {
            if (!o.live)
                printf("t %6.1f s  pitch %+6.2f deg (theta0 %+.1f)  speed %+6.0f  %s\n", t / 1000.0, pitch, c.theta0, speed,
                       zeroing ? "zeroing" : (need_zero ? "waiting for Enter to zero" :
                       (f.state == FS_OFF ? "OFF after a fall: stand it up near theta0" : "waiting: hold it near theta0")));
            next_status_ms += 1000;
        }
        if (t >= next_log_ms) {
            fprintf(log, "%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%s,%s,%.2f,%.3f,%ld,%.4f\n", t, c.speed_cmd, speed, pitch,
                    o.co.pitch_target, o.co.error, o.co.pid_output, o.left, o.right,
                    zeroing ? "ZEROING" : fall_state_name(f.state),
                    (f.state == FS_BRAKE || o.done) ? fall_reason_name(f.rec.reason) : "-", rate, f.brake_duty, count, zero);
            next_log_ms += LOG_MS;
            while (next_log_ms <= t) next_log_ms += LOG_MS;
        }
        tick(&next);
    }

    motors_off();
    fclose(log);
    fclose(sum);
    pwm_cleanup();
    enc_cleanup();
    imu_cleanup();
    printf("%s%s. %d fall(s). Logs: %s, %s\n", err ? "Stopped: " : "Exit", err ? err : "", f.n_falls, fname, sname);
    return err ? 1 : 0;
}
