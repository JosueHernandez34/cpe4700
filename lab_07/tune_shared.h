#ifndef TUNE_SHARED_H
#define TUNE_SHARED_H

/* Values shared between the control loop thread (main.c) and the tuning window (tune_gui.c).
 * Everything is an atomic, so neither side ever waits for the other. */
#include <stdatomic.h>

/* Why the last run ended (end_reason). */
enum { END_NONE = 0, END_TIMER, END_STOPPED, END_CUTOFF, END_BLOCK_REST, END_LOG_FAILED, END_PAD_LOST };

/* Zero calibration (calib_state). */
enum { CAL_NONE = 0, CAL_SAMPLING, CAL_DONE, CAL_MOVED, CAL_REFUSED };

typedef struct {
    /* set by the window, read by the control loop every pass */
    _Atomic double theta0, kp, ki, kd, kv;
    _Atomic double speed_value;         /* edges/s typed in the window: the speed target in hold + drive mode */
    _Atomic double run_secs;            /* length of a run in seconds of LIVE time; 0 = until Stop */
    _Atomic int    mode;                /* MODE_FREE or MODE_DRIVE (balance_ctrl.h) */
    _Atomic int    deadband_on;         /* 1 = deadband compensation on */
    _Atomic int    start_req;           /* 1 = start a run (opens a new log, then waits to arm) */
    _Atomic int    stop_req;            /* 1 = end the run now: motors off, log closed, program keeps running */
    _Atomic int    quit;                /* 1 = end the program */
    _Atomic int    calib_req;           /* 1 = measure the pitch zero: robot held still at its balance point, motors off */

    /* slider ranges and defaults, written once before the window opens */
    double theta0_min, theta0_max;
    double d_theta0, d_kp, d_ki, d_kd, d_kv;

    /* written by the control loop, read by the window */
    _Atomic double pitch, pitch_target, speed, speed_cmd, left, right;
    _Atomic double run_left;            /* seconds of live time left in a timed run */
    _Atomic int    state;               /* 0 waiting to arm, 1 armed, 2 live, 3 tripped, 4 idle (no run) */
    _Atomic int    trip_reason;         /* 1 cutoff, 2 resting on a block stop */
    _Atomic int    end_reason;          /* END_* of the last run */
    _Atomic int    run_no;              /* number of the current or last run */
    _Atomic int    calib_state;         /* CAL_* */
    _Atomic int    calib_seq;           /* counts successful calibrations (the window then sets the balance angle to 0) */
    _Atomic double calib_left;          /* seconds of sampling left */
    _Atomic double calib_zero;          /* the zero in force, raw IMU frame, deg */
    _Atomic int    done;                /* 1 = the control loop has ended */
    const char    *err;                 /* why it ended, valid once done is 1 */
    char           log_buf[2][220];     /* name of the current or last run log; the loop fills the buffer that log_idx does not */
    _Atomic int    log_idx;             /* which log_buf the window should show */
} tune_t;

/* Opens the tuning window and returns when it is closed (or when t->done is set). 0 = ok. */
int tune_gui_run(tune_t *t);
int tune_gui_available(void);           /* 1 if a display can be opened */

#endif
