#ifndef TUNE_SHARED_H
#define TUNE_SHARED_H

/* Values shared between the control loop thread (main.c) and the tuning window (tune_gui.c).
 * Everything is an atomic, so neither side ever waits for the other. */
#include <stdatomic.h>

/* Why the last run ended (end_reason). */
enum { END_NONE = 0, END_TIMER, END_STOPPED, END_CUTOFF, END_BLOCK_REST, END_LOG_FAILED, END_PAD_LOST, END_FALL, END_RECOVER };

/* Zero calibration (calib_state). */
enum { CAL_NONE = 0, CAL_SAMPLING, CAL_DONE, CAL_MOVED, CAL_REFUSED };

typedef struct {
    /* set by the window, read by the control loop every pass */
    _Atomic double theta0, kp, ki, kd, kv;
    _Atomic double kv_range;            /* outer speed loop limit: pitch target stays within theta0 +/- this (deg) */
    _Atomic double kp_d, ki_d, kd_d, kv_d, kv_range_d;   /* DRIVING FORWARD set (speed command > 0); the five above are the standstill set */
    _Atomic double kp_g, ki_g, kd_g, kv_g, kv_range_g;   /* GET UP AND STABILIZE set: used in Drive calibrate (and while Hold + drive is getting up); the standstill set is only for sitting still with no commands */
    _Atomic double kp_r, ki_r, kd_r, kv_r, kv_range_r;   /* DRIVING BACKWARD set (speed command < 0) */
    _Atomic double i_decay_s, kv_damp_rate;              /* integral bleed-off time (0 = straight to 0), and the pitch rate where Kv starts being turned down (0 = off) */
    _Atomic double kv_scale_now, integral_now;           /* written by the loop for the window */
    _Atomic double i_reset;                              /* accumulated error (integral, deg*s) above which it is set back to 0; 0 = off */
    _Atomic double kv_thresh;                            /* outer speed loop: standstill Kv/limit while |speed command| is below this (edges/s), driving ones at or above it */
    _Atomic double kff;                                  /* speed feedforward: duty per edges/s of measured speed (balance_ctrl.h KFF_MAX is the ceiling) */
    _Atomic double cal_drive_s;                          /* drive calibration: seconds of each drive (1 to 20) */
    /* drive calibration progress, written by the control loop: index 0 = driving backward, 1 = driving forward */
    _Atomic int    cal_clean[2], cal_done[2], cal_cycles, cal_last_res, cal_last_dir, cal_last_hits;
    _Atomic double cal_last_hz, cal_last_peak;
    _Atomic double max_duty;            /* PWM ceiling: the final clamp on both wheel commands */
    _Atomic double deadband_duty;       /* duty added by the deadband compensation (when deadband_on) */
    _Atomic double speed_value;         /* edges/s typed in the window: the speed target in hold + drive mode */
    _Atomic double run_secs;            /* length of a run in seconds of LIVE time; 0 = until Stop */
    _Atomic int    mode;                /* MODE_FREE or MODE_DRIVE (balance_ctrl.h) */
    _Atomic int    deadband_on;         /* 1 = deadband compensation on */
    _Atomic int    start_req;           /* 1 = start a run (opens a new log, then waits to arm) */
    _Atomic int    stop_req;            /* 1 = end the run now: motors off, log closed, program keeps running */
    _Atomic int    quit;                /* 1 = end the program */
    _Atomic int    calib_req;           /* 1 = measure the pitch zero: robot held still at its balance point, motors off */
    /* wedge recovery (recover_ctrl.h) settings, used in MODE_RECOVER */
    _Atomic double rec_kick, rec_kb, rec_accel, rec_lead, rec_kdc, rec_drive_speed, rec_drive_s;   /* get-up values: forward wedge */
    _Atomic double rec_kick_b, rec_kb_b, rec_accel_b, rec_lead_b, rec_kdc_b;                       /* the same for the back wedge */
    /* fall guard + brake (fall_ctrl.h): replaces the bare PID outside the balance zone */
    _Atomic int    fall_on;             /* 1 = fall detection and braking in force */
    _Atomic int    getup_burst;         /* Hold + drive and Drive calibrate: 1 = get up with the Wedge recover burst first; 0 = just drive off the wedge */
    _Atomic int    cal_stage;           /* Drive calibrate stage 1 to 3 (reward.h); saved, so a later run goes on where the last one ended */
    _Atomic double wind_f, wind_b;      /* learned slow-down time (s) at the end of a forward / backward drive */
    _Atomic int    cal_learn;           /* Drive calibrate: 1 = reward + learner (reward.h); 0 = the old rule (Kp/Kd steps on wedge touches) */
    _Atomic int    drive_brake;         /* Hold + drive: 1 = a fall brakes and parks it on its wedge; 0 = falls are ignored, it keeps driving */
    _Atomic int    brake_on;            /* 1 = brake after a fall, 0 = cut the motors (coast) */
    _Atomic double fall_deg;            /* fall = pitch this far from the balance angle */
    _Atomic double stop_margin;         /* fall = pitch this close to a wedge/stop angle */
    _Atomic double brake_mult;          /* brake duty per wheel speed = this x (1 / motor gain Km) */
    _Atomic double brake_max;           /* brake duty limit */
    _Atomic double max_lean;            /* dynamic guard: fall when the pitch is this far from the balance angle, whatever the target (0 = off) */
    _Atomic double setdown_deg;         /* hold + drive: B leans it this far toward a wedge, then lets go */
    _Atomic double rec_retries;         /* automatic get-up retries per get-up the user starts (whole number, slider) */

    /* slider ranges and defaults, written once before the window opens */
    double theta0_min, theta0_max;
    double d_theta0, d_kp, d_ki, d_kd, d_kv, d_deadband, d_max_duty, d_kv_range;
    double d_kp_d, d_ki_d, d_kd_d, d_kv_d, d_kv_range_d, d_cal_drive_s;
    double d_kff, d_kv_thresh, d_i_reset, d_i_decay_s, d_kv_damp_rate;
    double d_kp_g, d_ki_g, d_kd_g, d_kv_g, d_kv_range_g;
    double d_fall_deg, d_stop_margin, d_brake_mult, d_brake_max, d_max_lean, d_setdown_deg, d_rec_retries;
    char   settings_path[512];          /* every slider, checkbox and the mode are saved here on each change and loaded at start */
    double d_rec_kick, d_rec_kb, d_rec_accel, d_rec_lead, d_rec_kdc, d_rec_drive_speed, d_rec_drive_s;
    double d_rec_kick_b, d_rec_kb_b, d_rec_accel_b, d_rec_lead_b, d_rec_kdc_b;

    /* written by the control loop, read by the window */
    _Atomic double pitch, pitch_target, speed, speed_cmd, left, right;
    _Atomic double run_left;            /* seconds of live time left in a timed run */
    _Atomic int    state;               /* 0 waiting to arm, 1 armed, 2 live, 3 tripped, 4 idle (no run), 5 fall: braking, 6 wedge recovery running */
    _Atomic int    trip_reason;         /* 1 cutoff, 2 resting on a block stop */
    _Atomic int    end_reason;          /* END_* of the last run */
    _Atomic int    run_no;              /* number of the current or last run */
    _Atomic int    calib_state;         /* CAL_* */
    _Atomic int    calib_seq;           /* counts successful calibrations (the window then sets the balance angle to 0) */
    _Atomic double calib_left;          /* seconds of sampling left */
    _Atomic double calib_zero;          /* the zero in force, raw IMU frame, deg */
    _Atomic int    fall_n;              /* falls since the program started (0 = none yet) */
    _Atomic int    fall_reason, fall_brake_end;   /* FALL_* and BRAKE_* of the last fall (fall_ctrl.h) */
    _Atomic double fall_pitch, fall_dev, fall_rate, fall_brake_ms, fall_travel;   /* last fall: pitch, deg from theta0, deg/s, brake time, edges */
    _Atomic int    rec_phase, rec_side, rec_outcome;     /* wedge recovery: RP_* phase, -1 back / +1 forward wedge (0 unknown), RO_* */
    _Atomic double rec_ho_rate, rec_ho_dist, rec_reach, rec_rest;   /* handover rate toward balance (deg/s), degrees still to go then, furthest past balance, rest pitch */
    _Atomic int    rec_tries_left, rec_n_retries;   /* retries left for the current get-up, retries started this run */
    _Atomic int    rec_pickups, rec_good;   /* hold + drive: pickups tried, pickups that got up */
    _Atomic double kv_range_used;       /* the speed loop limit in force (the slider, cut to stay inside max_lean) */
    _Atomic int    done;                /* 1 = the control loop has ended */
    const char    *err;                 /* why it ended, valid once done is 1 */
    char           log_buf[2][220];     /* name of the current or last run log; the loop fills the buffer that log_idx does not */
    _Atomic int    log_idx;             /* which log_buf the window should show */
} tune_t;

/* Opens the tuning window and returns when it is closed (or when t->done is set). 0 = ok. */
int tune_gui_run(tune_t *t);
int tune_gui_available(void);           /* 1 if a display can be opened */

#endif
