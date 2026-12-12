#ifndef THR_SHARED_H
#define THR_SHARED_H

/*
 * Lab 07 threaded build: shared data and the thread API (Step A design, 11/25).
 *
 * Threads (6 counting main): main, control, log (these three are in thr_core.c), plus the encoder thread
 * for each encoder and the gamepad thread that the modules already start.
 *   control  owns the PWM and the IMU. Fixed period (absolute sleep on CLOCK_MONOTONIC). Never takes a lock,
 *            never writes a file, never prints. It publishes one snapshot per pass.
 *   log      owns the CSV files. Wakes every 20 ms on an absolute sleep, copies the snapshot and writes one row.
 *   main     runs the window (or waits in console mode), prints warnings and events, shuts everything down.
 * balance_ctrl.c is used as it is.
 */
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include "balance_ctrl.h"
#include "tune_shared.h"

/* Staleness limits (Josue 11/25 06:50). They produce WARNINGS only; the motors are not cut by them. */
#define THR_LIM_IMU_MS    30     /* no good IMU read for this long */
#define THR_LIM_ENC_MS    150    /* encoder thread heartbeat unchanged for this long */
#define THR_LIM_PAD_MS    300    /* gamepad thread heartbeat unchanged (only counted while a pad is connected) */
#define THR_LIM_CTRL_MS   50     /* control thread pass counter unchanged for this long */
#define THR_JOIN_TIMEOUT_MS 500  /* shutdown: wait this long for a thread before giving up on it */

/* ---- Warning status: one entry per source. The terminal print uses it now, the bot display can read it later. ---- */
enum { SRC_IMU, SRC_ENC0, SRC_ENC1, SRC_PAD, SRC_CTRL, SRC_COUNT };
enum { ST_OK = 0, ST_STALE, ST_FAILED };     /* ST_FAILED: the gamepad is disconnected */

typedef struct {
    _Atomic int      state;
    _Atomic long     age_ms;       /* how stale it was at the last update while bad */
    _Atomic long     wall_ms;      /* wall clock (ms since 1970) of the last state change */
    _Atomic long     run_ms;       /* time since the threads started, at the last state change */
    _Atomic unsigned seq;          /* counts state changes */
} thr_status_t;

/* ---- Snapshot: everything the log row, the status line and the checks need, from ONE control pass.
 * A sequence counter makes the copy consistent: the writer (control) never waits, the reader retries. ---- */
enum {
    S_PASS, S_T_MS, S_SPEED_CMD, S_SPEED, S_PITCH, S_PITCH_TARGET, S_ERROR, S_PID, S_LEFT, S_RIGHT, S_PASS_US,
    S_DB_OUT, S_RATE_RAW, S_RATE, S_SPEED_RAW,             /* debug CSV: output after the deadband, pitch rate unfiltered and filtered, speed before the filter */
    S_RUN_NO, S_RUN_ACTIVE, S_STATE,                       /* STATE: 0 waiting, 1 armed, 2 live, 3 tripped, 4 idle */
    S_P_THETA0, S_P_KP, S_P_KI, S_P_KD, S_P_KV, S_P_KV_SLIDER, S_P_MODE, S_P_DB, S_P_SPEEDVAL,
    S_COUNT
};

typedef struct {
    _Atomic unsigned seq;
    _Atomic double   v[S_COUNT];
} thr_snap_t;

void thr_snap_write(thr_snap_t *s, const double *vals);            /* control thread only */
int  thr_snap_read(thr_snap_t *s, double *vals);                   /* any thread; 0 = ok, -1 = gave up */

/* ---- Messages from a thread to main (one producer per queue, so no lock). ---- */
#define THR_MSG_SLOTS 64
#define THR_MSG_LEN   200
typedef struct {
    char text[THR_MSG_SLOTS][THR_MSG_LEN];
    _Atomic unsigned head, tail;
    _Atomic long dropped;
} thr_msgq_t;
void thr_msg(thr_msgq_t *q, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

/* ---- Timing record (only in --timing runs): one entry per control pass, written to a CSV by main after the run. ---- */
typedef struct {
    long   pass;
    long   t_us, work_us, imu_us, pwm_us, late_us;
    double raw_pitch, speed;
} thr_rec_t;

typedef struct thr {
    /* ---- set by the caller before thr_start ---- */
    ctrl_t   c;                 /* gains, theta0, stops (like run_t in main.c) */
    double   pitch_zero;
    int      drive;             /* console run: sticks on */
    tune_t  *tn;                /* NULL = console run (one log for the whole run); else the tuning window */
    FILE    *console_log;       /* console run: log file, opened and closed by main, written by the log thread */
    FILE    *console_debug;     /* console run: debug CSV, opened and closed by main, written by the log thread */
    FILE    *changes;           /* window run: settings-changes file, opened and closed by main, written by the log thread */
    int      timing;            /* 1 = timing run: PWM held at 0, no pad needed, no trip, ends after timing_secs */
    double   timing_secs;
    thr_rec_t *rec;             /* timing run: array for rec_cap entries (allocated by main) */
    long     rec_cap;
    /* In-window zero calibration saves the new zero through this (NULL = do not save). Called by the control thread
     * only while no run is active, so the motors are off. keep_stops: also store the two block stops (raw frame). */
    void   (*save_zero)(double zero, int keep_stops, double stop_fwd_raw, double stop_back_raw);

    /* ---- shared while running ---- */
    thr_snap_t   snap;
    thr_status_t st[SRC_COUNT];
    thr_msgq_t   qc;            /* produced by the control thread */
    thr_msgq_t   ql;            /* produced by the log thread */
    _Atomic int  stop;          /* 1 = end the run */
    _Atomic int  log_failed;    /* log thread could not open a run file */
    _Atomic int  ctrl_done;     /* control thread has left its loop */
    _Atomic long rec_n;
    _Atomic long n_pass;
    long long    t0_ns;         /* CLOCK_MONOTONIC when the threads started */

    /* ---- results, valid after the threads are joined ---- */
    const char  *err;           /* why the control loop ended (NULL = normal) */
    long         n_overrun;     /* passes that started more than one period late */
    double       work_sum_us, work_max_us;
    long         rows_written, rows_dropped;

    pthread_t    th_ctrl, th_log;
    int          started;

    /* ---- main-thread watcher state ---- */
    unsigned     seen_seq[SRC_COUNT];
    long long    last_repeat_ns[SRC_COUNT];
    double       watch_last_pass;
    long long    watch_pass_change_ns, watch_next_status_ns;
} thr_t;

int  thr_start(thr_t *T);                       /* starts the control and log threads; 0 = ok */
void thr_request_stop(thr_t *T);                /* async-signal-safe */
int  thr_shutdown(thr_t *T, FILE *out);         /* stop flag, join (timeout), PWM zero. 0 = clean, -1 = a thread was stuck */
void thr_watch(thr_t *T, FILE *out);            /* main thread: print messages, warnings and the 1 s status line */
long thr_run_ms(const thr_t *T);                /* ms since the threads started */

#endif
