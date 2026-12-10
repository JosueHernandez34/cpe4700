#ifndef FALL_CTRL_H
#define FALL_CTRL_H

/*
 * Fall test, step 1: fall detection and braking. No gamepad, no recovery. Control logic only, no hardware
 * (same idea as balance_ctrl.c): fall_main.c feeds it measurements and writes its outputs to the PWM;
 * test_fall.c feeds it fake measurements so it can be checked with the robot switched off.
 *
 * The balance PID (balance_ctrl.c, unchanged) only runs near the balance angle. Outside that it is not used:
 *
 *   WAIT_ARM  motors off. Hold the robot within ARM_BAND_DEG of theta0 for ARM_HOLD_MS (balance_ctrl.c arming).
 *   BALANCE   the Lab 07 PID. Any of these ends it, on that very pass:
 *               ANGLE   |pitch - theta0| > fall_deg
 *               STOP    pitch within stop_margin of a recorded wedge/stop angle (before it lands on it)
 *               SAT     the PID output sat at the duty ceiling for sat_ms (the PID has run out of authority)
 *               SPEED   the wheel speed stayed above run_speed in one direction for run_ms (runaway)
 *               TRIP    balance_ctrl.c's own cutoff or block-rest trip
 *   BRAKE     velocity control, NOT the PID: both wheels get duty = -k_brake x wheel speed (clamped to brake_max),
 *             which drives the wheel speed to zero. Ends when |speed| < done_speed for done_ms (STOPPED), or
 *             after brake_max_ms (TIMEOUT). brake_on = 0 skips it: motors cut at once (coast), for comparison.
 *   Dynamic guard (dyn = 1, used by the tuning window): while driving, the speed loop leans the pitch target away from
 *             theta0 on purpose, so ANGLE is measured from the pitch TARGET, not theta0, and a pitch that is already swinging
 *             back toward the target at tilt_rate or more is let off unless it is past fall_deg + tilt_extra. LEAN: the
 *             pitch is more than max_lean from theta0 whatever the target (keep it under the wedge angle with the wedges
 *             on; 0 = off). SPEED compares the wheel speed with the speed command, not with zero.
 *   OFF       motors off; the fall is recorded. Stand the robot back up near theta0 and it arms again (WAIT_ARM).
 *
 * Pitch convention (balance_ctrl.h): degrees from the calibrated zero, forward lean positive.
 * Speed: encoder A-edges per second of the feedback wheel, forward positive. +duty drives both wheels forward.
 */

#include "balance_ctrl.h"

enum { FS_WAIT_ARM = 0, FS_BALANCE, FS_BRAKE, FS_OFF };
enum { FALL_NONE = 0, FALL_ANGLE, FALL_STOP, FALL_SAT, FALL_SPEED, FALL_TRIP,
       FALL_NOLIFT, FALL_NOCATCH, FALL_OVER, FALL_NOSTABLE,     /* these four come from the wedge recovery (recover_ctrl.h) */
       FALL_USER, FALL_LEAN };   /* USER: a set-down asked for (B, drive mode); LEAN: past max_lean from theta0 (dynamic guard) */
enum { BRAKE_STOPPED = 0, BRAKE_TIMEOUT, BRAKE_SKIPPED };

/* Defaults (all can be changed on the fall_test command line). */
#define FALL_DEG_DEF        5.0      /* deg from theta0 */
#define FALL_STOP_MARGIN    2.0      /* deg short of a stop/wedge angle */
#define FALL_STOP_MIN_DEV   3.0      /* ... but the STOP rule never trips closer than this to the balance angle (a stop near the balance point would otherwise fire while balancing) */
#define FALL_SAT_FRAC       0.98     /* "at the ceiling" = |PID duty| >= this x max_duty ... */
#define FALL_SAT_MS         250      /* ... for this long */
#define FALL_RUN_SPEED      2500.0   /* edges/s; balancing runs p95 ~960, p99 ~1670 (12/2 logs) */
#define FALL_RUN_MS         500
#define MOTOR_GAIN_KM       ROBOT_MOTOR_GAIN_KM
#define BRAKE_MULT          1.5      /* brake duty per edges/s = this x (1 / Km): 1.5x the duty that would hold that speed */
#define BRAKE_K             (BRAKE_MULT / ROBOT_MOTOR_GAIN_KM)
#define BRAKE_MAX_DUTY      0.40
#define BRAKE_DONE_SPEED    150.0    /* edges/s */
#define BRAKE_DONE_MS       100
#define BRAKE_MAX_MS        800
#define FALL_TILT_RATE      30.0     /* deg/s back toward the target that lets a tilt past fall_deg off (dynamic guard) */
#define FALL_TILT_EXTRA     2.0      /* deg: ... but never past fall_deg + this */
#define FALL_MAX_LEAN       4.0      /* deg from theta0: the wedges touch at about 4.2 (back) and 5.0 (forward), 12/7 falls */
#define FALL_LEAN_MARGIN    1.5      /* the window keeps the speed loop's lean target this far inside max_lean */
#define FALL_IMU_BAD_DEG    120.0    /* |pitch| beyond this is a failed IMU read (a failed read shows ~170 deg) */

typedef struct {
    int    n;                 /* fall number, from 1 */
    int    reason;            /* FALL_* */
    long   t_ms;              /* when it was detected (caller's clock) */
    double pitch, rate, speed, duty;   /* at detection: pitch (deg), pitch rate (deg/s), wheel speed (edges/s), PID duty */
    int    brake_end;         /* BRAKE_* */
    long   brake_ms;          /* how long the brake ran */
    long   travel;            /* encoder edges the feedback wheel turned from detection to motors off */
    double peak_dev;          /* largest |pitch - theta0| from detection to motors off (deg) */
    double pitch_end;         /* pitch when the motors went off */
    double balanced_s;        /* how long it balanced before this fall */
} fall_rec_t;

typedef struct {
    /* settings */
    double fall_deg, stop_margin;
    double sat_frac;  int sat_ms;
    double run_speed; int run_ms;
    int    brake_on;
    double k_brake, brake_max, done_speed;
    int    done_ms, brake_max_ms;
    int    dyn;                 /* 1 = dynamic guard (see above); 0 = everything from theta0 (default, step 1) */
    int    no_detect;           /* 1 = while balancing, no fall is ever declared: the PID keeps driving, even on a wedge (Hold + drive
                                   with "Brake and park on a fall" off). The controller's own safety cutoff and a bad IMU read still stop it. */
    double max_lean, tilt_rate, tilt_extra;

    /* state (read-only for the caller) */
    int    state;
    long   t_state;           /* when the current state began */
    long   sat_since, run_since, done_since;   /* -1 = not counting */
    int    run_sgn;
    long   count0;            /* encoder count at detection */
    double brake_duty;        /* duty the brake wrote this pass */
    int    n_falls;
    fall_rec_t rec;           /* the current / last fall */
} fall_t;

typedef struct {
    long   t_ms;              /* monotonic ms */
    double pitch;             /* deg from the zero */
    double rate;              /* deg/s, forward positive */
    double speed;             /* edges/s, forward positive */
    long   count;             /* encoder count of the feedback wheel (for the distance travelled) */
    double steer;             /* -1 .. +1, passed to the balance controller while balancing (0 = straight) */
} fall_in_t;

typedef struct {
    double left, right;       /* duty, exactly what is written to the PWM */
    ctrl_out_t co;            /* the balance controller's numbers (zeros outside BALANCE, except pitch_target and error) */
    int    live;              /* 1 = motors driven this pass (BALANCE or BRAKE) */
    int    fell;              /* 1 on the pass a fall is detected */
    int    done;              /* 1 on the pass the motors go off after a fall: rec is complete */
    int    imu_bad;           /* 1 = the pitch is not a real reading: the caller must stop everything */
} fall_out_t;

void fall_init(fall_t *f);
void fall_begin(fall_t *f, long t_ms);   /* go straight to BALANCE (the caller has armed the controller): used by the wedge recovery */
/* Declare a fall now (any reason): the wheels are braked from this pass on; fall_step then finishes the brake. */
void fall_trigger(fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out, int why);
void fall_reset(fall_t *f);   /* back to WAIT_ARM, keeps the settings and the fall count (call with ctrl_rearm at a run start) */
void fall_step(fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out);
const char *fall_state_name(int s);
const char *fall_reason_name(int r);
const char *fall_brake_name(int b);

#endif
