#define _POSIX_C_SOURCE 200809L
/* Lab 08 off-robot demo: speech thread + a 20 ms loop that logs the CSV. NO motors, no IMU: pitch and PWM columns are 0.
 * It shows the whole voice path (heard text, confirmation sound, target change, CSV). Ctrl+C ends it. */
#include <signal.h>
#include <stdio.h>
#include <time.h>
#include "voice_thread.h"

static volatile sig_atomic_t stop;
static void on_int(int s) { (void)s; stop = 1; }

int main(int argc, char **argv)
{
    static voice_shared_t sh;
    const char *model = argc > 1 ? argv[1] : "/home/user-4700/vosk-models/vosk-model-small-en-us-0.15";
    const char *csv = argc > 2 ? argv[2] : "lab08_voice_demo.csv";
    signal(SIGINT, on_int);
    FILE *f = fopen(csv, "w");
    if (!f) { perror(csv); return 1; }
    fprintf(f, "time_ms,recognized_command,audio_feedback,target_speed,target_turn,pitch_deg,pitch_target_deg,left_pwm,right_pwm\n");
    if (voice_start(&sh, model)) return 1;
    printf("Say: forward reverse left right fast slow stop. Ctrl+C to end. Logging %s\n", csv);
    struct timespec t0, next;
    clock_gettime(CLOCK_MONOTONIC, &t0); next = t0;
    unsigned seen = 0;
    while (!stop) {
        next.tv_nsec += 20000000L;
        if (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        long ms = (next.tv_sec - t0.tv_sec) * 1000L + (next.tv_nsec - t0.tv_nsec) / 1000000L;
        unsigned s = atomic_load(&sh.seq);
        const char *w = "", *a = "0";
        if (s != seen) { w = vc_name(atomic_load(&sh.last_cmd)); a = "1"; seen = s; }
        fprintf(f, "%ld,%s,%s,%.1f,%.3f,0,0,0,0\n", ms, w, a, atomic_load(&sh.speed), atomic_load(&sh.turn));
    }
    voice_stop();
    fclose(f);
    printf("\nstopped\n");
    return 0;
}
