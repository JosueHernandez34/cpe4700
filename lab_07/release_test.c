/*
 * release_test: motors-off pendulum test for the Lab 07 model (no PWM, no motors).
 *
 * This program never includes pwm.h and never calls pwm_init or pwm_set_duty, so it cannot drive the
 * motors. It only READS the IMU (pitch and gyro) and the two encoders and writes them to a CSV every 5 ms.
 *
 * Use (robot on the floor, wheels free to roll, nothing else running that holds the IMU or the encoders):
 *   sudo ./release_test [seconds] [label]        default 30 s, label "run"
 * 1. Start it, hold the robot on the FORWARD block stop, keep it still for 2 s.
 * 2. Press Enter just before you let go (this writes mark = 1 in the log), then let it fall freely.
 * 3. Catch it before it hits the floor if needed, put it back on a stop, press Enter again (mark = 2) and repeat.
 *    Do this three times from the forward stop and three times from the back stop (6 releases).
 * Ctrl-C ends the run early; the file is closed either way.
 *
 * What it gives: the free fall of the pitch (a1 and a2 of the pendulum), the wheel motion that goes with it,
 * the gyro axis that matches the pitch (sets IMU_PITCH_RATE_AXIS and SIGN), and the real time between samples.
 * The pitch column is in the raw IMU frame (not zero-corrected): pitch = wrap180(180 - BNO055 pitch).
 * Columns: t_us, mark, pitch_deg, gx_dps, gy_dps, gz_dps, count_0, count_1, read_us
 *   read_us = time the IMU and gyro reads took in this sample.
 * Build (no hardware needed to compile):
 *   gcc -Wall -Wextra -O2 -I../modules -o release_test release_test.c ../modules/imu.c ../modules/bno055.c \
 *       ../modules/encoder.c -lgpiod -lpthread -lm
 * Note: with the program stopped the motor driver sits at zero duty; whether the wheels then coast or are
 * braked by the driver is not known and is part of what this test shows (watch the encoder counts).
 */
#define _POSIX_C_SOURCE 200809L
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "encoder.h"
#include "imu.h"

#define PERIOD_NS 5000000L   /* 5 ms: twice the IMU's 100 Hz update rate */

static volatile sig_atomic_t running = 1;
static void on_signal(int s) { (void)s; running = 0; }

static double wrap180(double a)
{
    if (!isfinite(a)) return 180.0;
    while (a > 180.0) a -= 360.0;
    while (a <= -180.0) a += 360.0;
    return a;
}

static long long now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000000LL + t.tv_nsec / 1000;
}

int main(int argc, char **argv)
{
    double seconds = argc > 1 ? atof(argv[1]) : 30.0;
    const char *label = argc > 2 ? argv[2] : "run";
    if (seconds <= 0.0 || seconds > 300.0) { fprintf(stderr, "seconds must be 0..300\n"); return 1; }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (imu_init() != 0 || enc_init() != 0) { fprintf(stderr, "init failed (need sudo for I2C and GPIO)\n"); return 1; }

    char fname[160], stamp[32];
    time_t wall = time(NULL);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", localtime(&wall));
    snprintf(fname, sizeof fname, "release_%s_%s.csv", label, stamp);
    FILE *f = fopen(fname, "w");
    if (!f) { perror(fname); enc_cleanup(); imu_cleanup(); return 1; }
    fprintf(f, "t_us,mark,pitch_deg,gx_dps,gy_dps,gz_dps,count_0,count_1,read_us\n");

    printf("Motors are NOT used. Logging %.0f s to %s\n"
           "Hold the robot still on a stop, press Enter just before you let go (mark +1), repeat for each release.\n",
           seconds, fname);

    int mark = 0;
    long long t0 = now_us();
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    while (running && (now_us() - t0) < (long long)(seconds * 1e6)) {
        struct pollfd pf = { 0, POLLIN, 0 };
        if (poll(&pf, 1, 0) > 0 && (pf.revents & POLLIN)) {
            char buf[64];
            if (read(0, buf, sizeof buf) > 0) { mark++; printf("mark %d at %.2f s\n", mark, (now_us() - t0) / 1e6); }
        }

        long long a = now_us();
        double pitch = wrap180(180.0 - get_imu_pitch());
        double g[3] = { NAN, NAN, NAN };
        if (get_imu_gyro(&g[0], &g[1], &g[2]) != 0) g[0] = g[1] = g[2] = NAN;
        long long b = now_us();

        fprintf(f, "%lld,%d,%.4f,%.3f,%.3f,%.3f,%d,%d,%lld\n", a - t0, mark, pitch, g[0], g[1], g[2],
                enc_get_count(0), enc_get_count(1), b - a);

        next.tv_nsec += PERIOD_NS;
        if (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }

    fclose(f);
    enc_cleanup();
    imu_cleanup();
    printf("Done. Closed %s (marks: %d)\n", fname, mark);
    return 0;
}
