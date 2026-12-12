#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
/* Lab 09 wheel demo. NO balancing, no IMU, no gamepad: the color cards just spin the wheels so the response can be seen with the
 * robot on a block. Green card = both wheels forward, red card = stop, no card = keep the last state. Duty is small and clamped.
 *   sudo -E ./wheel_demo --thr 10 [--steady 3] [--sensor 1] [--no-display] [--secs 0]     (needs root for PWM/GPIO, like lab07)
 * Ctrl+C stops the wheels at once. Log: lab09_wheels.csv, one row every 20 ms (handout columns; pitch columns are 0 here). */
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "pwm.h"
#include "robot_params.h"
#include "camera_thread.h"

#define TURN_GAIN   0.75     /* duty per unit of turn (same as lab_08) */
#define MAX_DUTY    0.40     /* hard clamp for this demo (handout limit is 0.75) */
#define MIN_DUTY    0.08     /* anything smaller is lifted over the 0.06 deadband so the wheel really turns */

static volatile sig_atomic_t stop;
static void on_int(int s) { (void)s; stop = 1; }

static double shape(double d)
{
    if (fabs(d) < 0.02) return 0.0;
    if (fabs(d) < MIN_DUTY) d = d < 0 ? -MIN_DUTY : MIN_DUTY;
    return d > MAX_DUTY ? MAX_DUTY : (d < -MAX_DUTY ? -MAX_DUTY : d);
}
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

int main(int argc, char **argv)
{
    double thr = -1, secs = 0; int steady = 3, sensor = 1, display = 1; const char *csv = "lab09_wheels.csv";
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--thr") && i + 1 < argc) thr = atof(argv[++i]);
        else if (!strcmp(argv[i], "--steady") && i + 1 < argc) steady = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--sensor") && i + 1 < argc) sensor = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--secs") && i + 1 < argc) secs = atof(argv[++i]);
        else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csv = argv[++i];
        else if (!strcmp(argv[i], "--no-display")) display = 0;
        else { fprintf(stderr, "unknown option %s\n", argv[i]); return 1; }
    }
    if (thr < 0) { fprintf(stderr, "--thr PERCENT is required (the threshold is your choice, see camera_demo for the numbers)\n"); return 1; }
    static color_shared_t sh;
    signal(SIGINT, on_int);
    if (pwm_init() != 0) { fprintf(stderr, "pwm_init failed (run with sudo -E)\n"); return 1; }
    pwm_set_duty(ROBOT_LEFT_CH, 0.0f); pwm_set_duty(ROBOT_RIGHT_CH, 0.0f);
    if (camera_start(&sh, thr, steady, sensor, display) != 0) { pwm_cleanup(); return 1; }
    FILE *f = fopen(csv, "w");
    if (f) fprintf(f, "time_ms,red_percent,green_percent,detected_color,target_speed,target_turn,pitch_deg,pitch_target_deg,left_pwm,right_pwm,avg_r,avg_g,avg_b,thr_percent\n");
    printf("Wheel demo (camera only, no balancing). ROBOT ON A BLOCK! Threshold %.1f %%, %d steady frames. Green card = forward, red card = stop. Ctrl+C = stop.\n", thr, steady);
    double t0 = now_s();
    while (!stop && (secs <= 0 || now_s() - t0 < secs)) {
        struct timespec d = { 0, 20000000L };
        nanosleep(&d, NULL);
        double t = now_s();
        double speed = atomic_load(&sh.speed), turn = atomic_load(&sh.turn);
        double base = speed / CC_SPEED_FULL;
        double l = shape(base - TURN_GAIN * turn), r = shape(base + TURN_GAIN * turn);
        pwm_set_duty(ROBOT_LEFT_CH, (float)l); pwm_set_duty(ROBOT_RIGHT_CH, (float)r);
        int det = atomic_load(&sh.detected);
        if (f) fprintf(f, "%ld,%.3f,%.3f,%s,%.1f,%.3f,0,0,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f\n", (long)((t - t0) * 1000), atomic_load(&sh.red_pct), atomic_load(&sh.green_pct),
                       cc_name(det), speed, turn, l, r,
                       atomic_load(&sh.avg_r), atomic_load(&sh.avg_g), atomic_load(&sh.avg_b), thr);
        static int prev = -1;
        if (det != CC_NONE && det != prev) { printf("  %s card -> speed %.0f, wheels left %+.2f right %+.2f\n", cc_name(det), speed, l, r); fflush(stdout); }
        if (det != CC_NONE) prev = det;
    }
    pwm_set_duty(ROBOT_LEFT_CH, 0.0f); pwm_set_duty(ROBOT_RIGHT_CH, 0.0f);
    camera_stop();
    pwm_cleanup();
    if (f) fclose(f);
    printf("\nwheels stopped\n");
    return 0;
}
