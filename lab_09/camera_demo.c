#define _POSIX_C_SOURCE 200809L
/* Lab 09 camera check and threshold logger. NO motors, no controller. Shows live video and prints red and green percent, and
 * writes every 20 ms to a CSV so the numbers for "no card", "red card" and "green card" can be compared to choose a threshold.
 *   ./camera_demo --thr 10 [--steady 3] [--sensor 1] [--no-display] [--secs 0] [--csv lab09_camera.csv]
 * --thr only decides what the program calls a detection on screen; the logged percentages do not depend on it. */
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "camera_thread.h"

static volatile sig_atomic_t stop;
static void on_int(int s) { (void)s; stop = 1; }
static long now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1000L + t.tv_nsec / 1000000L; }

int main(int argc, char **argv)
{
    double thr = 10.0, secs = 0; int steady = 3, sensor = 1, display = 1; const char *csv = "lab09_camera.csv";
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--thr") && i + 1 < argc) thr = atof(argv[++i]);
        else if (!strcmp(argv[i], "--steady") && i + 1 < argc) steady = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--sensor") && i + 1 < argc) sensor = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--secs") && i + 1 < argc) secs = atof(argv[++i]);
        else if (!strcmp(argv[i], "--csv") && i + 1 < argc) csv = argv[++i];
        else if (!strcmp(argv[i], "--no-display")) display = 0;
        else { fprintf(stderr, "unknown option %s\n", argv[i]); return 1; }
    }
    static color_shared_t sh;
    signal(SIGINT, on_int);
    if (camera_start(&sh, thr, steady, sensor, display) != 0) return 1;
    FILE *f = fopen(csv, "w");
    if (!f) { perror(csv); camera_stop(); return 1; }
    fprintf(f, "time_ms,red_percent,green_percent,detected_color\n");
    printf("Camera on (sensor %d). Threshold for the on-screen label: %.1f %%, %d steady frames. Ctrl+C to stop. Log: %s\n", sensor, thr, steady, csv);
    long t0 = now_ms(), last = 0; unsigned lastf = 0;
    while (!stop && (secs <= 0 || now_ms() - t0 < secs * 1000)) {
        struct timespec d = { 0, 20000000L }; nanosleep(&d, NULL);
        long t = now_ms() - t0;
        double rp = atomic_load(&sh.red_pct), gp = atomic_load(&sh.green_pct); int det = atomic_load(&sh.detected);
        fprintf(f, "%ld,%.3f,%.3f,%s\n", t, rp, gp, cc_name(det));
        if (t - last >= 500) {
            unsigned fr = atomic_load(&sh.frames);
            printf("red %6.2f %%  green %6.2f %%  %-5s  (%.0f fps)\n", rp, gp, det == CC_NONE ? "" : cc_name(det), (fr - lastf) * 1000.0 / (t - last));
            fflush(stdout); last = t; lastf = fr;
        }
    }
    camera_stop(); fclose(f);
    printf("stopped\n");
    return 0;
}
