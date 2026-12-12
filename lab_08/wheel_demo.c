#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
/* Lab 08 wheel-direction demo. NO balancing, no IMU, no gamepad: the voice words just spin the wheels so the directions can be seen
 * with the robot on a block. Duty is small and fixed by the words; the wheels stop 4 s after the last word (watchdog) and on Ctrl+C.
 *   sudo ./wheel_demo        (needs root for the PWM/GPIO, same as lab07)
 * +duty is forward on both wheels (pwm.c inverts channel 0). left = left wheel back, right wheel forward; right = the opposite. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <signal.h>
#include <stdio.h>
#include <time.h>
#include "pwm.h"
#include "encoder.h"
#include "robot_params.h"
#include "voice_thread.h"

#define TURN_GAIN   0.75     /* duty per unit of turn: left/right pivot at +-0.15 */
#define MAX_DUTY    0.40     /* hard clamp for this demo (handout limit is 0.75) */
#define MIN_DUTY    0.08     /* anything smaller is lifted over the 0.06 deadband so the wheel really turns */
#define WATCHDOG_S  4.0

static volatile sig_atomic_t stop;
static void on_int(int s) { (void)s; stop = 1; }

static double shape(double d)
{
    if (fabs(d) < 0.02) return 0.0;
    if (fabs(d) < MIN_DUTY) d = d < 0 ? -MIN_DUTY : MIN_DUTY;
    return d > MAX_DUTY ? MAX_DUTY : (d < -MAX_DUTY ? -MAX_DUTY : d);
}

static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static pid_t speech_pid;
static void on_int_child(int s) { (void)s; stop = 1; }

int main(int argc, char **argv)
{
    /* The motors need root, the microphone needs the logged-in user's audio session (root hears silence). So the speech
     * recogniser runs in a child process that drops to the sudo user; the target lives in shared memory both can see. */
    voice_shared_t *shp = mmap(NULL, sizeof *shp, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (shp == MAP_FAILED) { perror("mmap"); return 1; }
    memset(shp, 0, sizeof *shp);
    voice_shared_t *shared_p = shp;
#define sh (*shared_p)
    const char *model = "/home/user-4700/vosk-models/vosk-model-small-en-us-0.15", *csv_path = "lab08_wheels.csv";
    for (int i = 1; i < argc; i++) {                              /* [model folder] [--csv FILE] */
        if (!strcmp(argv[i], "--csv") && i + 1 < argc) csv_path = argv[++i];
        else if (argv[i][0] != '-') model = argv[i];
        else { fprintf(stderr, "unknown option %s\n", argv[i]); return 1; }
    }
    const char *su = getenv("SUDO_UID");
    if (geteuid() == 0 && su) {
        uid_t uid = (uid_t)atoi(su); gid_t gid = getenv("SUDO_GID") ? (gid_t)atoi(getenv("SUDO_GID")) : uid;
        speech_pid = fork();
        if (speech_pid == 0) {                                  /* child: speech as the normal user */
            char rt[64]; snprintf(rt, sizeof rt, "/run/user/%d", (int)uid);
            if (setgid(gid) || setuid(uid)) { perror("drop to user"); _exit(1); }
            setenv("XDG_RUNTIME_DIR", rt, 1); setenv("HOME", getenv("HOME") && strcmp(getenv("HOME"), "/root") ? getenv("HOME") : "/tmp", 1);
            signal(SIGINT, on_int_child);
            if (voice_start(&sh, model)) _exit(1);
            while (!stop) { struct timespec d = { 0, 50000000L }; nanosleep(&d, NULL); }
            voice_stop();
            _exit(0);
        }
        signal(SIGINT, on_int);
    } else {
        signal(SIGINT, on_int);
        if (voice_start(&sh, model)) return 1;                   /* not root: PWM will fail below, but the speech part can be tested */
    }
    if (pwm_init() != 0) { fprintf(stderr, "pwm_init failed (run with sudo)\n"); if (speech_pid > 0) kill(speech_pid, SIGINT); return 1; }
    if (enc_init() != 0) { fprintf(stderr, "enc_init failed (run with sudo)\n"); if (speech_pid > 0) kill(speech_pid, SIGINT); pwm_cleanup(); return 1; }
    pwm_set_duty(ROBOT_LEFT_CH, 0.0f); pwm_set_duty(ROBOT_RIGHT_CH, 0.0f);
    FILE *f = fopen(csv_path, "w");
    if (f) fprintf(f, "time_ms,recognized_command,audio_feedback,target_speed,target_turn,pitch_deg,pitch_target_deg,left_pwm,right_pwm,measured_speed\n");
    printf("Wheel demo (voice only, no gamepad). Robot on a block! Say: forward reverse left right fast slow stop. Wheels stop %.0f s after the last word. Ctrl+C = stop.\n", WATCHDOG_S);
    double t0 = now_s(), last_cmd = t0;
    unsigned seen = 0;
    while (!stop) {
        struct timespec d = { 0, 20000000L };
        nanosleep(&d, NULL);
        double t = now_s();
        unsigned s = atomic_load(&sh.seq);
        const char *w = ""; int fb = 0;
        if (s != seen) { seen = s; last_cmd = t; w = vc_name(atomic_load(&sh.last_cmd)); fb = 1; }
        if (t - last_cmd > WATCHDOG_S) { atomic_store(&sh.speed, 0.0); atomic_store(&sh.turn, 0.0); }
        double speed = atomic_load(&sh.speed), turn = atomic_load(&sh.turn);
        double base = speed / VC_SPEED_FULL;
        double l = shape(base - TURN_GAIN * turn), r = shape(base + TURN_GAIN * turn);
        pwm_set_duty(ROBOT_LEFT_CH, (float)l); pwm_set_duty(ROBOT_RIGHT_CH, (float)r);
        if (fb) { printf("  wheels: left %+.2f right %+.2f\n", l, r); fflush(stdout); }
        if (f) fprintf(f, "%ld,%s,%d,%.1f,%.3f,0,0,%.3f,%.3f,%.1f\n", (long)((t - t0) * 1000), w, fb, speed, turn, l, r,
                       0.5 * (enc_get_speed(ROBOT_LEFT_CH) + enc_get_speed(ROBOT_RIGHT_CH)));
    }
    pwm_set_duty(ROBOT_LEFT_CH, 0.0f); pwm_set_duty(ROBOT_RIGHT_CH, 0.0f);
    if (speech_pid > 0) { kill(speech_pid, SIGINT); waitpid(speech_pid, NULL, 0); } else voice_stop();
    enc_cleanup();
    pwm_cleanup();
    if (f) fclose(f);
    printf("\nwheels stopped\n");
    return 0;
}
