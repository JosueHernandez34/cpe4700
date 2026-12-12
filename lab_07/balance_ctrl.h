#ifndef BALANCE_CTRL_H
#define BALANCE_CTRL_H

/*
 * Lab 07 balance controller: the control math only, no hardware.
 * main.c feeds it measurements and writes its outputs to the PWM.
 * test_ctrl.c feeds it fake measurements, so the logic can be checked
 * with the robot switched off.
 *
 * Pitch convention (same as Lab 05): degrees, 0 = upright, forward lean positive.
 * Speed convention: encoder A-edges per second, forward positive.
 */

#include "robot_params.h"

/* ---- TUNING BLOCK ----
 * Robot-wide measured values (gains, angles, stops, cutoff, deadband, limits) live in
 * ~/dev/cpe4700/modules/robot_params.h. Change them there. They are mapped to the short names this
 * lab uses below. Values that only Lab 07 needs are defined here. */
#define THETA0_DEG          -1.4     /* Lab 07 default: where the 12/2 tuning ended (robot_params.h still holds 2.0 for the other labs) */
#define KP                  0.037    /* Lab 07 defaults = where the 12/2 tuning ended (robot_params.h keeps the old values for the other labs) */
#define KI                  0.024
#define KD                  0.0005
#define DRIVE_SIGN          ROBOT_DRIVE_SIGN
#define MAX_DUTY            ROBOT_HANDOUT_MAX_DUTY   /* Lab 07 default 0.75 (the handout limit); robot_params.h keeps 0.60 for the other labs */
#define STOP_FWD_RAW_DEG    ROBOT_STOP_FWD_RAW_DEG
#define STOP_BACK_RAW_DEG   ROBOT_STOP_BACK_RAW_DEG
#define PITCH_ZERO_DEFAULT_DEG ROBOT_PITCH_ZERO_DEG
#define CUT_FWD_DEG         ROBOT_CUTOFF_FWD_DEG
#define CUT_BACK_DEG        ROBOT_CUTOFF_BACK_DEG
#define CUTOFF_MIN_DEG      ROBOT_CUTOFF_MIN_DEG
#define CUTOFF_MAX_DEG      ROBOT_CUTOFF_MAX_DEG
#define DEADBAND_DUTY       0.06     /* Lab 07 default (Lab 04 measured 0.06) */
#define DEADBAND_RAMP       ROBOT_DEADBAND_RAMP
#define NEAR_BLOCK_DEG      ROBOT_NEAR_BLOCK_DEG
#define NEAR_BLOCK_RATE     ROBOT_NEAR_BLOCK_RATE
#define BLOCK_REST_MS       ROBOT_BLOCK_REST_MS

/* Lab 07 only. */
#define I_LIMIT         0.15     /* anti-windup: |Ki * integral| never above this (duty) */
#define KV              0.0018   /* deg of pitch target per (edges/s) of speed error (outer speed loop; 12/2 drive runs 52-56 used 0.0018-0.002) */
#define KFF             0.0      /* duty per (edges/s) of MEASURED speed added to the PID output (speed feedforward, 12/9 drive work). 0 = off.
                                  * It cancels part of the motor back-EMF, so the pitch loop no longer has to lean to pay for it while driving.
                                  * Keep it under KFF_MAX or the wheels run away; the 12/5 job-2 report gave 1/Km = 0.000165 for Km = 6073 edges/s per duty. */
#define KFF_MAX         0.00016
#define KFF_DEV_START_DEG 1.0    /* feedforward is also used when the pitch is off the balance angle: it starts at this many deg off ... */
#define KFF_DEV_FULL_DEG  2.0    /* ... and is at full strength this many deg off. (My placeholders, Josue 12/9: "falling off the balance point") */
#define OSC_TAU_S       0.5      /* smoothing time of the oscillation measure (smoothed |pitch rate|), s. My placeholder */
#define PITCH_TARGET_RANGE 5.0   /* pitch target stays within theta0 +/- this (deg) */
#define SPEED_SLEW      3000.0   /* edges/s per second: the speed command ramps to the stick value at this rate */
#define SPEED_MAX       2000.0   /* edges/s, clamp on the speed command */
#define STEER_DUTY      0.08     /* duty difference between the wheels at full steering stick and full steering speed */
#define STEER_FULL_SPEED 1000.0  /* edges/s: steering reaches its full strength at this speed command; below it the
                                  * strength scales with speed, so at a standstill the stick does nothing (no spin on the spot) */

/* Pitch zero rule (Lab 05 v2): see robot_params.h. "lab07 --cal" measures the stops and saves the zero;
 * the defaults there are used until pitch_zero.txt exists. */
_Static_assert(CUT_FWD_DEG >= CUTOFF_MIN_DEG && CUT_FWD_DEG <= CUTOFF_MAX_DEG &&
               CUT_BACK_DEG >= CUTOFF_MIN_DEG && CUT_BACK_DEG <= CUTOFF_MAX_DEG, "cutoff outside the allowed range");
/* Lab 05 rule: the pitch target stays inside half of the smaller cutoff. */
_Static_assert(THETA0_DEG <= 0.5 * (CUT_FWD_DEG < CUT_BACK_DEG ? CUT_FWD_DEG : CUT_BACK_DEG),
               "theta0 must be inside half of the smaller cutoff");
/* The block-rest trip (Lab 05 v2) needs theta0 outside the near-block zone, or balancing would look like resting. */
_Static_assert(THETA0_DEG < (STOP_FWD_RAW_DEG - PITCH_ZERO_DEFAULT_DEG) - NEAR_BLOCK_DEG &&
               THETA0_DEG > (STOP_BACK_RAW_DEG - PITCH_ZERO_DEFAULT_DEG) + NEAR_BLOCK_DEG,
               "theta0 must be outside the near-block zone");

#define ARM_BAND_DEG    2.0      /* motors stay off until |pitch - theta0| is within this ... */
#define ARM_HOLD_MS     500      /* ... for this long */

#define LOOP_MS_DT      ROBOT_LOOP_PERIOD_S

typedef struct {
    double theta0;        /* deg from the zero: the angle to balance at (starts at THETA0_DEG; the GUI changes it) */
    double kv;            /* deg of pitch target per (edges/s) of speed error (KV; --kv overrides) */
    double i_reset;       /* deg*s: integral CEILING. Past it the integral is pulled back (0 = off; tuning window slider) */
    double i_decay_s;     /* s: how it is pulled back. 0 = set straight to 0; > 0 = bleeds off exponentially with this time constant while it is above the ceiling */
    double kv_damp_rate;  /* deg/s: if the smoothed |pitch rate| goes past this the speed loop (Kv) is turned down, to 0 at twice this (0 = off) */
    double osc;           /* deg/s: smoothed |pitch rate| (time constant OSC_TAU_S) */
    double kv_scale;      /* 0 .. 1: factor applied to Kv this pass (1 = full) */
    double kff;           /* duty per edges/s of measured speed, added to the PID output (KFF; lab07 --kff overrides; held to 0 .. KFF_MAX) */
    double kp, ki, kd;    /* gains in force (start at KP, KI, KD from robot_params.h; lab07 --kp/--ki/--kd override) */
    double integral;      /* deg * s */
    double speed_cmd;     /* edges/s, signed */
    int    armed;
    int    tripped;       /* latched: tip-over seen, motors stay off */
    int    in_band_ms;
    int    block_rest_ms;
    double kv_range;      /* outer speed loop: the pitch target moves at most this far (deg) from theta0 (default PITCH_TARGET_RANGE; tuning window) */
    double max_duty;      /* PWM ceiling, final clamp on both wheel commands (default MAX_DUTY; tuning window slider, up to 0.9) */
    double deadband_duty; /* duty the deadband compensation adds (default DEADBAND_DUTY; tuning window slider) */
    int    deadband_on;   /* 1 = add the Lab 04 deadband compensation (default), 0 = leave it out (tuning window switch) */
    int    stops_valid;   /* 0 = no block stops known (stopper removed): block-rest trip is off */
    int    use_stops;     /* 1 = the block stops are used for the block-rest trip and the fall guard's STOP rule (default); 0 = ignore them (tuning window: the wedges replace the stopper) but keep them in pitch_zero.txt */
    double stop_fwd, stop_back;   /* block stops, deg from the zero (forward positive, back negative) */
} ctrl_t;

typedef struct {
    double pitch;         /* deg */
    double pitch_rate;    /* deg/s, forward positive */
    double speed;         /* edges/s measured, forward positive */
    double steer;         /* -1 .. +1 (+1 = full left turn) */
} ctrl_in_t;

typedef struct {
    double pitch_target;  /* deg */
    double error;         /* deg, pitch_target - pitch */
    double pid_output;    /* duty, after DRIVE_SIGN, before steering and clamp */
    double left, right;   /* duty, exactly what is written to the PWM */
} ctrl_out_t;

void ctrl_init(ctrl_t *c);
void ctrl_rearm(ctrl_t *c);    /* clear a trip and go back to the arming wait; keeps gains, theta0 and stops */
void ctrl_set_stops(ctrl_t *c, double fwd, double back);   /* from the calibration */

/* Joysticks. Left stick up (negative LY, as the pad reports it) = forward speed; right stick left
 * (negative RX) = left turn. Both inputs are -1 .. +1 after the pad's own deadzone. */
double ctrl_stick_speed(double ly);    /* target speed, edges/s */
double ctrl_stick_steer(double rx);    /* steering, -1 .. +1, +1 = left turn */

/* Tuning-window modes.
 *   MODE_FREE   free balance: Kv is forced to 0 (pure pitch PID), the sticks are ignored, the speed target is 0.
 *               The robot rolls back and forth as it balances.
 *   MODE_DRIVE  hold + drive: Kv as set in the window, the speed target is the typed value plus the left stick,
 *               the right stick steers. (With Kv = 0 the speed target has no effect on the pitch.) */
#define MODE_FREE   0
#define MODE_DRIVE  1
#define MODE_CALDRIVE 3  /* drive calibration (recover_ctrl.h): wedge -> get up -> drive 5 s -> set down -> the other way; tunes the driving gains per direction */
#define MODE_RECOVER 2   /* wedge recovery (recover_ctrl.h): sit on a wedge, get up, drive away from it, hold; the sticks are ignored */
double ctrl_mode_kv(int mode, double kv);
/* Two gain sets (Josue 12/7): STANDSTILL (Kp, Ki, Kd, Kv, speed loop limit) when no speed is commanded, DRIVING when it is.
 * Weight of the driving set: 0 at speed command 0, rising linearly to 1 at DRIVE_GAIN_BLEND edges/s, so the gains change
 * smoothly as the command ramps instead of jumping. Chosen by the COMMANDED speed, not the measured one, so a robot that
 * drifts while standing still keeps its standstill gains. */
#define DRIVE_GAIN_BLEND 300.0
double ctrl_drive_weight(double speed_cmd);
double ctrl_blend(double standstill, double driving, double w);
/* Outer (speed) loop only: the STANDSTILL Kv and limit apply while |speed command| is inside the threshold, the DRIVING ones outside it (a hard switch; the
 * command itself ramps at SPEED_SLEW). Returns the driving weight, 0 or 1. threshold <= 0: always driving. Josue 12/9. */
#define OUTER_THRESHOLD_DEFAULT DRIVE_GAIN_BLEND
double ctrl_outer_weight(double speed_cmd, double threshold);
double ctrl_kff_scale(double speed_cmd, double pitch_off_deg);   /* 0 .. 1: how much of kff is used. 0 when sitting still near the balance angle; full when driving (speed command, same fade as the gain sets) or when the pitch is far off the balance angle */
double ctrl_mode_speed_target(int mode, double typed_speed, double ly);   /* edges/s, clamped to +/-SPEED_MAX. Hold + drive: left stick only (0 when centred or no pad); typed_speed = speed at full stick, 0 = SPEED_MAX */
double ctrl_mode_steer(int mode, double rx);

/* Move the speed command toward target at SPEED_SLEW (call every loop pass with dt in seconds). */
void ctrl_set_speed(ctrl_t *c, double target, double dt);
void ctrl_zero_speed(ctrl_t *c);
double ctrl_steer_scale(const ctrl_t *c);   /* 0 .. 1, grows with |speed command| up to STEER_FULL_SPEED */

/* One loop pass (call every LOOP_MS_DT). Returns 1 if the motors are live,
 * 0 if they are off (not armed yet, or tripped). out is always filled. */
int ctrl_update(ctrl_t *c, const ctrl_in_t *in, ctrl_out_t *out);

#endif
