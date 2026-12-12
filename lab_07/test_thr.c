/*
 * Off-robot check of the threaded build: runs the REAL thr_core.c and balance_ctrl.c against the fake imu, pwm, encoder
 * and gamepad in stubs/. No hardware, no motors. Real time (about 30 s).
 *   make check_thr        (set THR_TEST_DIR to a scratch folder: the window-mode check writes its CSV files there)
 * Checks: one snapshot per row (rows never mix two passes), logged values equal the values written to the PWM, exactly one
 * row every 20 ms (also while the control thread is stalled), the IMU hold of at most 30 ms, the warnings for stale
 * IMU / encoder / gamepad / control thread (warnings only), controller lost and back, shutdown order and the stuck-thread
 * timeout, the run files of the window mode, and the thread count.
 */
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <linux/input.h>

#include "stubs/stub_hw.h"
#include "thr_shared.h"

static int fails;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg); } while (0)

static thr_t T;
static FILE *out;
static char *obuf;
static size_t osz;

static void begin(int drive, tune_t *tn)
{
    memset(&T, 0, sizeof T);
    stub_reset();
    ctrl_init(&T.c);
    T.pitch_zero = 0.0;
    T.drive = drive;
    T.tn = tn;
    if (!tn) { T.console_log = tmpfile(); T.console_debug = tmpfile(); }
    obuf = NULL; osz = 0;
    out = open_memstream(&obuf, &osz);
}

static void pump(int ms)
{
    for (int t = 0; t < ms; t += 20) { thr_watch(&T, out); usleep(20000); }
}

static const char *text(void) { fflush(out); return obuf ? obuf : ""; }

static void done(void)
{
    fclose(out);
    free(obuf);
    obuf = NULL;
    if (T.console_log) { fclose(T.console_log); T.console_log = NULL; }
    if (T.changes) { fclose(T.changes); T.changes = NULL; }
}

static int has(const char *s) { return strstr(text(), s) != NULL; }

static int count_tasks(void)
{
    DIR *d = opendir("/proc/self/task");
    int n = 0;
    struct dirent *e;
    if (!d) return -1;
    while ((e = readdir(d))) if (e->d_name[0] != '.') n++;
    closedir(d);
    return n;
}

static int read_rows(FILE *f, double rows[][9], int max)
{
    char line[256];
    int n = 0;
    rewind(f);
    while (n < max && fgets(line, sizeof line, f)) {
        if (sscanf(line, "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &rows[n][0], &rows[n][1], &rows[n][2], &rows[n][3], &rows[n][4],
                   &rows[n][5], &rows[n][6], &rows[n][7], &rows[n][8]) == 9) n++;
    }
    return n;
}

static double snap_val(int idx)
{
    double v[S_COUNT];
    return thr_snap_read(&T.snap, v) == 0 ? v[idx] : NAN;
}

static void arm(void) { pump(900); }       /* ARM_HOLD_MS passes of 1 ms inside the band, plus margin */

static double ROWS[600][9];

static void s_normal(void)
{
    printf("-- normal console run, 1.5 s\n");
    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    CHECK(thr_start(&T) == 0, "the threads start");
    pump(700);
    int tasks = count_tasks();
    printf("      threads in this process now: %d (test main, control, log; the encoder and gamepad threads are the real modules' and are not in this build)\n", tasks);
    CHECK(tasks == 3, "control and log are the only two threads added to main");
    CHECK(tasks + 3 <= 6, "with the encoder 0, encoder 1 and gamepad module threads the total is 6 or fewer");
    pump(800);
    int rc = thr_shutdown(&T, out);
    CHECK(rc == 0, "shutdown is clean");
    CHECK(atomic_load(&T.ctrl_done), "the control thread has ended");
    long calls = atomic_load(&stub.pwm_calls);
    usleep(100000);
    CHECK(calls == atomic_load(&stub.pwm_calls), "nothing writes the PWM after the shutdown");
    CHECK(atomic_load(&stub.pwm_last[0]) == 0.0 && atomic_load(&stub.pwm_last[1]) == 0.0, "both PWM channels end at 0");
    CHECK(atomic_load(&T.n_pass) > 1000, "the control thread ran more than 1000 passes in 1.5 s");
    int n = read_rows(T.console_log, ROWS, 600);
    printf("      rows: %d\n", n);
    CHECK(n >= 65 && n <= 80, "about one row per 20 ms (65 to 80 rows in 1.5 s)");
    int spaced = 1, written = 1, consistent = 1, live = 0;
    for (int i = 0; i < n; i++) {
        if (ROWS[i][0] != i * 20.0) spaced = 0;
        if (!stub_pair_written(ROWS[i][7], ROWS[i][8])) written = 0;
        if (fabs(ROWS[i][5] - (ROWS[i][4] - ROWS[i][3])) > 0.003) consistent = 0;
        if (ROWS[i][7] != 0.0) live = 1;
    }
    CHECK(spaced, "row times are exactly 0, 20, 40 ... ms");
    {   /* item 9: the debug CSV has one row per main row, same times, and real pass times */
        rewind(T.console_debug);
        char dl[256];
        int dn = 0, dsame = 1, dpass = 1;
        while (fgets(dl, sizeof dl, T.console_debug)) {
            double tm, db, rr, rf, pu, sr;
            if (sscanf(dl, "%lf,%lf,%lf,%lf,%lf,%lf", &tm, &db, &rr, &rf, &pu, &sr) == 6) {
                if (dn < n && tm != ROWS[dn][0]) dsame = 0;
                if (pu <= 0.0 || pu > 5000.0) dpass = 0;
                dn++;
            }
        }
        CHECK(dn == n, "debug CSV: one row for every main row");
        CHECK(dsame, "debug CSV: the row times equal the main file's");
        CHECK(dpass, "debug CSV: pass time column holds real values (0 to 5 ms)");
    }
    CHECK(written, "every logged left and right value was written to the PWM");
    CHECK(consistent, "every row is from one pass (error = pitch target - pitch in every row)");
    CHECK(live, "the motors went live");
    CHECK(has("Motors LIVE"), "the LIVE event is printed by main");
    CHECK(!has("WARNING"), "no warning in a healthy run");
    done();
}

static void s_imu(void)
{
    printf("-- IMU: a 15 ms failure is held, a 120 ms failure warns and trips as before\n");
    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    thr_start(&T);
    arm();
    atomic_store(&stub.imu_fail, 1); usleep(15000); atomic_store(&stub.imu_fail, 0);
    pump(300);
    thr_shutdown(&T, out);
    CHECK(T.err == NULL, "a 15 ms failed read does not end the run");
    CHECK(!has("IMU"), "and it prints no IMU warning (under the 30 ms limit)");
    done();

    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    thr_start(&T);
    arm();
    atomic_store(&stub.imu_fail, 1);
    pump(200);
    atomic_store(&stub.imu_fail, 0);
    pump(100);
    thr_shutdown(&T, out);
    CHECK(has("WARNING IMU: no good read for"), "a 120 ms or longer failure prints the IMU warning with the age");
    CHECK(T.err && strcmp(T.err, "cutoff exceeded") == 0, "past 30 ms the 0.0 goes through and the cutoff trips (existing behavior)");
    done();
}

static void s_encoder(void)
{
    printf("-- encoder 0 heartbeat stops for 400 ms\n");
    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    thr_start(&T);
    arm();
    stub_freeze_enc(0, 1);
    pump(400);
    CHECK(has("WARNING encoder 0: worker thread heartbeat unchanged"), "warning names encoder 0 and the age");
    CHECK(!has("encoder 1"), "encoder 1 is not mentioned");
    CHECK(snap_val(S_STATE) == 2.0, "the motors stay LIVE (warning only)");
    stub_freeze_enc(0, 0);
    pump(200);
    CHECK(has("encoder 0: ok again"), "an ok-again line is printed when the heartbeat returns");
    thr_shutdown(&T, out);
    CHECK(T.err == NULL, "the run was not ended");
    done();
}

static void s_pad_heartbeat(void)
{
    printf("-- gamepad thread heartbeat stops for 500 ms\n");
    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    thr_start(&T);
    arm();
    stub_freeze_pad(1);
    pump(500);
    CHECK(has("WARNING gamepad: worker thread heartbeat unchanged"), "warning names the gamepad thread");
    CHECK(snap_val(S_STATE) == 2.0, "the motors stay LIVE (warning only)");
    stub_freeze_pad(0);
    pump(200);
    CHECK(has("gamepad: ok again"), "ok-again line");
    thr_shutdown(&T, out);
    CHECK(T.err == NULL, "the run was not ended");
    done();
}

static void s_pad_lost(void)
{
    printf("-- controller lost and back during a drive run\n");
    begin(1, NULL);
    atomic_store(&stub.imu_wobble, 0.3);
    stub_set_pad(1, -1.0);                       /* left stick fully forward: speed command ramps to +2000 */
    thr_start(&T);
    pump(1500);
    CHECK(fabs(snap_val(S_SPEED_CMD) - SPEED_MAX) < 1.0, "the speed command reached the stick value");
    stub_set_pad(0, 0.0);
    pump(1000);
    CHECK(has("WARNING gamepad: controller disconnected"), "the disconnect warning is printed");
    CHECK(snap_val(S_SPEED_CMD) == 0.0, "speed command ramped to 0 (0.67 s ramp from 2000)");
    CHECK(snap_val(S_STATE) == 2.0 && !atomic_load(&T.ctrl_done), "the run goes on with the motors LIVE");
    stub_set_pad(1, -1.0);
    pump(500);
    CHECK(has("Controller is back"), "reconnect is announced");
    CHECK(snap_val(S_SPEED_CMD) == 0.0, "after the reconnect the speed command stays 0 until X is pressed");
    atomic_store(&stub.btn[BTN_WEST], 1);
    pump(100);
    atomic_store(&stub.btn[BTN_WEST], 0);
    pump(700);
    CHECK(has("taken back"), "X takes control back");
    CHECK(snap_val(S_SPEED_CMD) > 500.0, "the sticks work again, starting from 0 through the ramp");
    thr_shutdown(&T, out);
    CHECK(T.err == NULL, "no stop, no error");
    done();
}

static void s_stuck(void)
{
    printf("-- control thread stuck inside the PWM write\n");
    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    thr_start(&T);
    arm();
    atomic_store(&stub.pwm_hang, 1);
    pump(300);
    CHECK(has("WARNING control thread: no new pass for"), "main warns that the control thread stopped counting passes");
    int rc = thr_shutdown(&T, out);
    CHECK(rc == -1, "shutdown reports the stuck thread after the join timeout");
    CHECK(has("did not stop within"), "and says so");
    CHECK(atomic_load(&stub.pwm_last[0]) == 0.0 && atomic_load(&stub.pwm_last[1]) == 0.0, "main wrote 0 to both PWM channels");
    atomic_store(&stub.pwm_hang, 0);
    pthread_join(T.th_ctrl, NULL);
    CHECK(atomic_load(&T.ctrl_done), "the control thread ends once it is released");
    done();
}

static void s_log_spacing(void)
{
    printf("-- 20 ms log spacing while the control thread stalls for 300 ms\n");
    begin(0, NULL);
    atomic_store(&stub.imu_wobble, 0.5);
    thr_start(&T);
    arm();
    atomic_store(&stub.pwm_hang, 1);
    pump(300);
    atomic_store(&stub.pwm_hang, 0);
    pump(300);
    thr_shutdown(&T, out);
    int n = read_rows(T.console_log, ROWS, 600);
    int spaced = 1;
    for (int i = 0; i < n; i++) if (ROWS[i][0] != i * 20.0) spaced = 0;
    printf("      rows: %d\n", n);
    int run = 1, longest = 1;
    for (int i = 1; i < n; i++) {
        if (ROWS[i][3] == ROWS[i - 1][3] && ROWS[i][7] == ROWS[i - 1][7]) run++; else run = 1;
        if (run > longest) longest = run;
    }
    printf("      longest run of identical rows: %d\n", longest);
    CHECK(n >= 70, "the log kept writing: about one row per 20 ms over the whole 1.5 s");
    CHECK(longest >= 12, "during the stall it wrote the last snapshot again every 20 ms (about 15 rows for 300 ms)");
    CHECK(spaced, "every row is exactly 20 ms after the last (no gap, no catch-up burst)");
    CHECK(T.rows_dropped == 0, "no row was skipped");
    done();
}

static void s_window(void)
{
    printf("-- window mode: run files, settings changes, zero calibration\n");
    static tune_t tn;
    memset(&tn, 0, sizeof tn);
    begin(0, &tn);
    T.changes = tmpfile();
    atomic_store(&tn.theta0, 2.0); atomic_store(&tn.kp, KP); atomic_store(&tn.ki, 0.0); atomic_store(&tn.kd, KD);
    atomic_store(&tn.kv, 0.0); atomic_store(&tn.mode, MODE_FREE); atomic_store(&tn.deadband_on, 1);
    atomic_store(&tn.run_secs, 0.0);
    atomic_store(&tn.state, 4);
    thr_start(&T);
    pump(200);
    atomic_store(&tn.start_req, 1);
    pump(800);
    CHECK(atomic_load(&tn.run_no) == 1 && atomic_load(&tn.state) >= 1, "Start begins run 1 (waiting or armed or live)");
    char first[220];
    snprintf(first, sizeof first, "%s", tn.log_buf[atomic_load(&tn.log_idx)]);
    CHECK(first[0] != '\0' && access(first, F_OK) == 0, "the log thread opened the run file");
    CHECK(has("Run 1 started"), "the start message is printed by main");
    atomic_store(&tn.kp, 0.02);
    pump(100);
    atomic_store(&tn.stop_req, 1);
    pump(200);
    CHECK(atomic_load(&tn.end_reason) == END_STOPPED && has("Run ended: Stop pressed"), "Stop ends the run");
    atomic_store(&tn.start_req, 1);
    pump(500);
    char second[220];
    snprintf(second, sizeof second, "%s", tn.log_buf[atomic_load(&tn.log_idx)]);
    CHECK(strcmp(first, second) != 0 && access(second, F_OK) == 0, "run 2 has its own file");
    atomic_store(&tn.stop_req, 1);
    pump(200);
    atomic_store(&tn.calib_req, 1);
    pump(3400);
    CHECK(atomic_load(&tn.calib_state) == CAL_DONE, "zero calibration finishes in 3 s");
    CHECK(fabs(atomic_load(&tn.calib_zero) - 2.0) < 0.05, "and finds the raw pitch of the fake IMU (2.0)");
    thr_shutdown(&T, out);

    FILE *f = fopen(first, "r");
    char line[256];
    int lines = 0, header_ok = 0;
    if (f) {
        while (fgets(line, sizeof line, f)) {
            if (lines == 0) header_ok = strncmp(line, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm", 20) == 0;
            lines++;
        }
        fclose(f);
    }
    printf("      run 1 file: %d lines\n", lines);
    CHECK(header_ok && lines > 20, "run 1 file has the 9-column header and rows, closed cleanly");
    {   /* item 9: window runs write a second file next to the run file */
        char dn[260];
        snprintf(dn, sizeof dn, "%s", first);
        char *dot = strrchr(dn, '.');
        if (dot) strcpy(dot, "_debug.csv");
        FILE *g = fopen(dn, "r");
        int dl = 0, dh = 0;
        if (g) {
            while (fgets(line, sizeof line, g)) { if (dl == 0) dh = strncmp(line, "time_ms,output_after_deadband,pitch_rate_raw_dps", 48) == 0; dl++; }
            fclose(g);
        }
        printf("      run 1 debug file: %d lines\n", dl);
        CHECK(dh && dl == lines, "run 1 has a _debug.csv with its header and one row per main row");
    }
    rewind(T.changes);
    int ch = 0;
    while (fgets(line, sizeof line, T.changes)) ch++;
    CHECK(ch >= 1, "the Kp change was written to the changes file");
    CHECK(atomic_load(&T.ctrl_done) && atomic_load(&tn.done), "the window sees the control thread end (done = 1)");
    done();
}

int main(void)
{
    const char *dir = getenv("THR_TEST_DIR");
    if (dir && chdir(dir) != 0) { perror(dir); return 1; }
    s_normal();
    s_imu();
    s_encoder();
    s_pad_heartbeat();
    s_pad_lost();
    s_stuck();
    s_log_spacing();
    s_window();
    printf(fails ? "\n%d CHECK(S) FAILED\n" : "\nALL CHECKS PASSED\n", fails);
    return fails ? 1 : 0;
}
