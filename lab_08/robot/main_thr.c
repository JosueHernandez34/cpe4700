/*
 * Lab 07, threaded build (lab07_thr). Runs BESIDE the polling build (main.c, program lab07), which stays as the fallback.
 * The control logic is balance_ctrl.c, the same file for both builds. Design: thr_shared.h and cc_reports/lab07_stepA_thread_design.md.
 *
 *   sudo ./lab07_thr --kp 0.015 --ki 0 --kd 0.005            balance in place, console run (needs the controller)
 *   sudo ./lab07_thr --drive ...                             sticks on
 *   sudo -E ./lab07_thr --gui                                tuning window (same window as lab07 --gui)
 *   sudo ./lab07_thr --timing 60                             MOTORS-OFF TIMING RUN: PWM is only ever written with 0, no controller
 *                                                            needed, writes lab07_timing_<time>.csv (one row per control pass)
 * Same options as lab07: --theta0 --kp --ki --kd --kv --no-deadband. The zero calibration commands (--cal, --cal-balance, --zero)
 * stay in lab07; this build reads the same pitch_zero.txt (it lives next to the program, so run them from the same folder).
 *
 * Threads: main, control, log, plus encoder 0, encoder 1 and the gamepad thread that the modules start (6 in all).
 * Warnings (stale IMU, encoder or gamepad heartbeat, control thread stalled) are printed here; they never cut the motors.
 * A lost controller: speed and steering go to 0, the bot keeps balancing, X takes control again. START and tip-over end the run.
 */
#define _POSIX_C_SOURCE 200809L
#include <dirent.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <glib.h>

#include "encoder.h"
#include "gamepad.h"
#include "imu.h"
#include "pwm.h"
#include "thr_shared.h"
#include "voice_thread.h"

extern voice_shared_t *g_voice;       /* Lab 08 */
static voice_shared_t voice_sh;
#define VOSK_MODEL_DEFAULT "/home/user-4700/vosk-models/vosk-model-small-en-us-0.15"

#define ZERO_NAME      "pitch_zero.txt"
#define CONNECT_WAIT_MS 10000

static thr_t T;                        /* static: zero-filled, lives for the whole run */
static char zero_path[512] = ZERO_NAME;

static void on_signal(int sig) { (void)sig; thr_request_stop(&T); }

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

/* File holds: zero, forward stop raw, back stop raw (same file and format as lab07). */
static double load_zero(double stops[2])
{
    double zero, f, b;
    stops[0] = STOP_FWD_RAW_DEG  - PITCH_ZERO_DEFAULT_DEG;
    stops[1] = STOP_BACK_RAW_DEG - PITCH_ZERO_DEFAULT_DEG;
    FILE *z = fopen(zero_path, "r");
    if (z && fscanf(z, "%lf %lf %lf", &zero, &f, &b) == 3 && isfinite(zero)) {
        fclose(z);
        stops[0] = f - zero;
        stops[1] = b - zero;
        if (isfinite(f) && isfinite(b))
            printf("Pitch zero %+.3f deg, stops %+.2f / %+.2f (from %s)\n", zero, stops[0], stops[1], zero_path);
        else
            printf("Pitch zero %+.3f deg, no stops saved: block-rest trip off (from %s)\n", zero, zero_path);
        return zero;
    }
    if (z) fclose(z);
    printf("Pitch zero %+.3f deg (Lab 05 default; run lab07 --cal to measure)\n", PITCH_ZERO_DEFAULT_DEG);
    return PITCH_ZERO_DEFAULT_DEG;
}

static void save_zero(double zero, int keep_stops, double f_raw, double b_raw)
{
    FILE *z = fopen(zero_path, "w");
    if (!z) { perror(zero_path); return; }
    if (keep_stops) fprintf(z, "%.4f %.4f %.4f\n", zero, f_raw, b_raw);
    else fprintf(z, "%.4f nan nan\n", zero);
    fclose(z);
}

static void shutdown_hw(void)
{
    pwm_set_duty(ROBOT_LEFT_CH, 0.0f);
    pwm_set_duty(ROBOT_RIGHT_CH, 0.0f);
    pwm_cleanup();
    enc_cleanup();
    imu_cleanup();
    gp_cleanup();
}

/* The window mode has no loop of its own for main, so the watcher runs on a GLib timer in the window thread. */
static gboolean watch_cb(gpointer d)
{
    (void)d;
    thr_watch(&T, stdout);
    return G_SOURCE_CONTINUE;
}

/* Threads of this process (timing run record): ids and the count, from /proc. */
static int list_threads(char *buf, size_t len)
{
    DIR *d = opendir("/proc/self/task");
    int n = 0;
    size_t used = 0;
    if (!d) return -1;
    struct dirent *e;
    while ((e = readdir(d))) {
        if (e->d_name[0] == '.') continue;
        n++;
        if (used < len) used += (size_t)snprintf(buf + used, len - used, "%s ", e->d_name);
    }
    closedir(d);
    return n;
}

int main(int argc, char **argv)
{
    const char *dev = NULL;
    int use_voice = 0;
    double kp = KP, ki = KI, kd = KD, kv = 0.0, theta0 = THETA0_DEG;   /* item 1: Kv starts at 0 until the pitch loop alone holds 30 s; --kv overrides */
    int drive = 0, gui = 0, no_deadband = 0, timing = 0;
    double timing_secs = 0.0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--drive") == 0) drive = 1;
        else if (strcmp(argv[i], "--gui") == 0) gui = 1;
        else if (strcmp(argv[i], "--voice") == 0) use_voice = 1;
        else if (strcmp(argv[i], "--no-deadband") == 0) no_deadband = 1;
        else if (strcmp(argv[i], "--timing") == 0 && i + 1 < argc) { timing = 1; timing_secs = atof(argv[++i]); }
        else if (strcmp(argv[i], "--theta0") == 0 && i + 1 < argc) theta0 = atof(argv[++i]);
        else if (strcmp(argv[i], "--kv") == 0 && i + 1 < argc) kv = atof(argv[++i]);
        else if (strcmp(argv[i], "--kp") == 0 && i + 1 < argc) kp = atof(argv[++i]);
        else if (strcmp(argv[i], "--ki") == 0 && i + 1 < argc) ki = atof(argv[++i]);
        else if (strcmp(argv[i], "--kd") == 0 && i + 1 < argc) kd = atof(argv[++i]);
        else if (strcmp(argv[i], "--cal") == 0 || strcmp(argv[i], "--cal-balance") == 0 || strcmp(argv[i], "--zero") == 0) {
            fprintf(stderr, "%s is done with ./lab07 (the polling build); this build reads the same pitch_zero.txt.\n", argv[i]);
            return 1;
        }
        else dev = argv[i];
    }
    if (timing && (timing_secs <= 0.0 || timing_secs > 300.0)) { fprintf(stderr, "--timing needs seconds between 0 and 300\n"); return 1; }
    if (timing && gui) { fprintf(stderr, "--timing and --gui cannot be combined\n"); return 1; }
    find_zero_path();

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (gp_init(dev) != 0) { fprintf(stderr, "gamepad init failed\n"); return 1; }   /* also in a timing run, so the thread count is the real one */
    if (!gui && !timing) {
        printf("Waiting for controller...\n");
        for (int ms = 0; ms < CONNECT_WAIT_MS && !atomic_load(&T.stop) && !gp_is_connected(); ms += 10) {
            struct timespec d = { 0, 10000000L };
            nanosleep(&d, NULL);
        }
        if (!gp_is_connected()) { fprintf(stderr, "no controller found\n"); gp_cleanup(); return 1; }
    }
    if (pwm_init() != 0 || enc_init() != 0 || imu_init() != 0) {
        fprintf(stderr, "init failed (need sudo for sysfs/GPIO/I2C?)\n");
        gp_cleanup();
        return 1;
    }
    pwm_set_duty(ROBOT_LEFT_CH, 0.0f);
    pwm_set_duty(ROBOT_RIGHT_CH, 0.0f);

    double stops[2] = { 0, 0 };
    double pitch_zero = load_zero(stops);
    if (gui && !tune_gui_available()) {
        fprintf(stderr, "no display for the tuning window. Run it on the Jetson's own screen, with: sudo -E ./lab07_thr --gui\n");
        shutdown_hw();
        return 1;
    }

    ctrl_init(&T.c);
    ctrl_set_stops(&T.c, stops[0], stops[1]);
    T.c.kp = kp; T.c.ki = ki; T.c.kd = kd; T.c.kv = kv; T.c.theta0 = theta0;
    T.c.deadband_on = !no_deadband;
    T.pitch_zero = pitch_zero;
    T.drive = drive;
    T.timing = timing;
    T.timing_secs = timing_secs;
    T.save_zero = save_zero;

    /* Allowed balance angles (same rule as lab07): inside half the cutoff, outside the "resting on a stop" zone. */
    double lo = -0.5 * CUT_BACK_DEG, hi = 0.5 * CUT_FWD_DEG;
    if (T.c.stops_valid) {
        double sh = T.c.stop_fwd > T.c.stop_back ? T.c.stop_fwd : T.c.stop_back;
        double sl = T.c.stop_fwd > T.c.stop_back ? T.c.stop_back : T.c.stop_fwd;
        if (sl + NEAR_BLOCK_DEG > lo) lo = sl + NEAR_BLOCK_DEG;
        if (sh - NEAR_BLOCK_DEG < hi) hi = sh - NEAR_BLOCK_DEG;
    }
    if (theta0 < lo || theta0 > hi) {
        fprintf(stderr, "--theta0 %g is outside the allowed range %.2f to %.2f deg. Nothing was started.\n", theta0, lo, hi);
        shutdown_hw();
        return 1;
    }

    char stamp[32], fname[160], dgname[180], cname[180], tname[160];
    time_t wall = time(NULL);
    struct tm tmv;
    localtime_r(&wall, &tmv);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tmv);
    snprintf(fname, sizeof fname, "lab07thr_%s_th%g_kp%g_ki%g_kd%g%s.csv", stamp, theta0, kp, ki, kd, drive ? "_drive" : "");
    snprintf(dgname, sizeof dgname, "lab07thr_%s_th%g_kp%g_ki%g_kd%g%s_debug.csv", stamp, theta0, kp, ki, kd, drive ? "_drive" : "");
    snprintf(cname, sizeof cname, "lab07thr_%s_gui_changes.csv", stamp);
    snprintf(tname, sizeof tname, "lab07_timing_%s.csv", stamp);

    static tune_t tn;
    if (gui) {
        T.changes = fopen(cname, "w");
        if (!T.changes) { perror(cname); shutdown_hw(); return 1; }
        fprintf(T.changes, "time_ms,theta0_deg,kp,ki,kd,kv,mode,deadband,speed_value_edges_per_s\n");
        tn.theta0_min = lo; tn.theta0_max = hi;
        tn.d_theta0 = THETA0_DEG; tn.d_kp = KP; tn.d_ki = KI; tn.d_kd = KD; tn.d_kv = 0.0;
        atomic_store(&tn.theta0, theta0); atomic_store(&tn.kp, kp); atomic_store(&tn.ki, ki);
        atomic_store(&tn.kd, kd); atomic_store(&tn.kv, kv);
        atomic_store(&tn.speed_value, 0.0);
        atomic_store(&tn.run_secs, 10.0);
        atomic_store(&tn.mode, drive ? MODE_DRIVE : MODE_FREE);
        atomic_store(&tn.deadband_on, !no_deadband);
        atomic_store(&tn.state, 4);
        atomic_store(&tn.calib_zero, pitch_zero);
        T.tn = &tn;
    } else if (!timing) {
        T.console_log = fopen(fname, "w");
        if (!T.console_log) { perror(fname); shutdown_hw(); return 1; }
        if (use_voice) fprintf(T.console_log, "time_ms,recognized_command,audio_feedback,target_speed,target_turn,pitch_deg,pitch_target_deg,left_pwm,right_pwm\n");
        else fprintf(T.console_log, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm\n");
        T.console_debug = fopen(dgname, "w");
        if (!T.console_debug) { perror(dgname); fclose(T.console_log); shutdown_hw(); return 1; }
        fprintf(T.console_debug, "time_ms,output_after_deadband,pitch_rate_raw_dps,pitch_rate_filtered_dps,pass_time_us,speed_before_filter\n");
    }
    if (timing) {
        T.rec_cap = (long)(timing_secs * 1500.0) + 1000;
        T.rec = calloc((size_t)T.rec_cap, sizeof *T.rec);
        if (!T.rec) { fprintf(stderr, "out of memory\n"); shutdown_hw(); return 1; }
    }

    printf("Angle %g deg, Kp %g, Ki %g, Kd %g, Kv %g. %s\n", theta0, kp, ki, kd, kv,
           timing ? "TIMING RUN: the PWM is written with 0 only." : (drive ? "Sticks ON." : "Balance in place only: sticks are ignored (add --drive)."));
    if (gui) printf("Tuning window: changes log to %s. Each run writes its own lab07thr_<time>_run<N>_*.csv.\n", cname);
    else if (!timing) printf("Logging to %s (debug columns in %s)\nHold the robot near %.1f deg; motors go live after %d ms inside +/-%.1f deg.\n", fname, dgname, theta0, ARM_HOLD_MS, ARM_BAND_DEG);

    if (use_voice) {
        if (!drive || gui || timing) { fprintf(stderr, "--voice needs --drive, and works in the console run only (no --gui, no --timing).\n"); shutdown_hw(); return 1; }
        g_voice = &voice_sh;
        if (voice_start(&voice_sh, VOSK_MODEL_DEFAULT) != 0) { fprintf(stderr, "could not start the speech thread\n"); shutdown_hw(); return 1; }
        printf("Voice ON: say forward, reverse, left, right, fast, slow, stop. The controller stays connected as the stop button.\n");
    }
    if (thr_start(&T) != 0) {
        fprintf(stderr, "could not start the threads\n");
        shutdown_hw();
        return 1;
    }

    char threads[512] = "";
    int n_threads = 0;
    if (gui) {
        g_timeout_add(50, watch_cb, NULL);
        tune_gui_run(&tn);                         /* returns when the window is closed or the control thread ended */
        atomic_store(&tn.quit, 1);
    } else {
        int listed = 0;
        while (!atomic_load(&T.stop)) {
            thr_watch(&T, stdout);
            if (timing && !listed && thr_run_ms(&T) > 1000) { n_threads = list_threads(threads, sizeof threads); listed = 1; }
            struct timespec d = { 0, 20000000L };
            nanosleep(&d, NULL);
        }
    }
    int stuck = thr_shutdown(&T, stdout);
    if (T.console_log) fclose(T.console_log);
    if (T.console_debug) fclose(T.console_debug);
    if (T.changes) fclose(T.changes);

    if (timing) {
        long n = atomic_load(&T.rec_n);
        FILE *f = fopen(tname, "w");
        if (f) {
            fprintf(f, "# lab07_thr --timing %g: PWM written with 0 only. Threads seen 1 s into the run: %d (task ids: %s)\n", timing_secs, n_threads, threads);
            fprintf(f, "# control period %.0f us. late_us = how late the pass started after its deadline; work_us = whole pass; imu_us, pwm_us = those two calls\n",
                    ROBOT_LOOP_PERIOD_S * 1e6);
            fprintf(f, "pass,t_us,work_us,imu_us,pwm_us,late_us,raw_pitch,speed0\n");
            for (long i = 0; i < n; i++) {
                thr_rec_t *r = &T.rec[i];
                fprintf(f, "%ld,%ld,%ld,%ld,%ld,%ld,%.4f,%.1f\n", r->pass, r->t_us, r->work_us, r->imu_us, r->pwm_us, r->late_us, r->raw_pitch, r->speed);
            }
            fclose(f);
            printf("Timing: %ld passes, mean work %.0f us, max %.0f us, %ld passes started more than one period late. Threads: %d. Wrote %s\n",
                   n, n ? T.work_sum_us / n : 0.0, T.work_max_us, T.n_overrun, n_threads, tname);
        } else perror(tname);
        free(T.rec);
    }
    if (use_voice) voice_stop();
    shutdown_hw();
    if (T.err) { fprintf(stderr, "Stopped: %s.\n", T.err); return 1; }
    return stuck ? 1 : 0;
}
