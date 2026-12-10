#ifndef RECOVER_CTRL_H
#define RECOVER_CTRL_H

/*
 * Step 2: sit on either wedge, get up, drive away from the wedge it started on. No gamepad. Control logic only, no
 * hardware (like balance_ctrl.c and fall_ctrl.c): the tuning window feeds it measurements and writes its outputs.
 * test_recover.c feeds it scripted measurements, so the logic can be checked with the robot switched off.
 *
 * Direction words: "toward balance" = the way the pitch has to move to reach the balance angle theta0.
 *   back wedge    pitch below theta0, body must rotate forward  -> wheels BACK  (negative duty) during the burst
 *   forward wedge pitch above theta0, body must rotate back     -> wheels FORWARD (positive duty)
 * Afterwards the robot drives AWAY from the wedge it started on: from the back wedge forward, from the forward wedge back.
 *
 *   WAIT       motors off. Waits until the robot sits still on a wedge: more than min_dev_deg from theta0 and slower than
 *              still_rate for still_ms. That fixes the side and the rest angle.
 *   COUNTDOWN  motors off, hands off (countdown_ms). Moved meanwhile: back to WAIT.
 *   PICKUP     both wheels get a burst: duty = kb x (degrees still to go), at least kick_min, at most burst_max. It ends the
 *              moment the PREDICTED stop is at balance:  dist_pred = dist - rate^2 / (2 x accel)  <= lead, with rate toward
 *              balance. (accel is the deceleration the controller can deliver, deg/s^2: the knob that sets how early it
 *              lets go.) No handover in burst_ms: NO_LIFT.
 *   CATCH      the balance PID with a large Kd (kd_catch) and no speed loop: heavy damping, so the swing stops at balance
 *              instead of going past it. Ends when within catch_band of theta0 and slower than catch_rate for 30 ms.
 *              Past theta0 by over_deg: OVERSHOOT. No catch in catch_ms: NO_CATCH.
 *   SETTLE     the normal gains. Kd and Kv ramp from the catch values to the window's values over ramp_ms. Balance until
 *              |pitch - theta0| < stable_band and |speed| < stable_speed for stable_ms (else NOT_STABLE after settle_ms).
 *   DRIVE      speed command = drive_speed away from the wedge for drive_ms (the speed loop leans the robot for it).
 *   HOLD       speed command 0, hold balance for hold_ms. Then the attempt is a success: motors off, finished.
 *   From CATCH on, the fall guard (fall_ctrl.c) watches everything: a fall brakes the wheels and ends the attempt (FELL).
 *   Every failure goes through fall_trigger: the wheels are braked to zero speed, then the motors are off.
 *
 * Drive mode (cont = 1, the tuning window's Hold + drive): the same pieces, run by the gamepad, and a run never ends on a fall.
 *   PARKED     (RS_WAIT) motors off. A pressed while it sits still on a wedge (more than min_dev from theta0): PICKUP at once,
 *              no countdown. Held upright near theta0 instead: it arms the normal way and drives.
 *   PICKUP, CATCH, SETTLE as above (SETTLE never fails here: after settle_ms it drives anyway). Then DRIVE: the speed command
 *              follows user_speed (the sticks) until something ends it.
 *   SETDOWN    B while balancing: the speed command goes to 0 and the balance angle is leaned toward the nearest wedge (the side
 *              it leans now) at setdown_rate. At setdown_deg from theta0 it lets go: brake to zero wheel speed, motors off, and it
 *              tips the last degree or two onto the wedge: PARKED.
 *   A fall while driving (fall guard), a failed pickup, or B during a pickup: brake, motors off, PARKED. Press A to get up again.
 *
 * Retries (both modes): a get-up the user starts (Start in Wedge recover, A in drive mode) sets tries_left = retries. Each failure
 * after it (any fall reason except a set-down asked for with B) uses one: the brake runs, the motors go off, and it tries again
 * (Wedge recover: WAIT, still, countdown, PICKUP; drive mode: still on the wedge for REC_RETRY_STILL_MS, then PICKUP). With none
 * left, Wedge recover ends the attempt as before and drive mode stays PARKED. B sets tries_left to 0.
 */

#include "fall_ctrl.h"
#include "reward.h"

enum { RS_WAIT = 0, RS_COUNTDOWN, RS_PICKUP, RS_CATCH, RS_RUN, RS_SETDOWN };
enum { RP_WAIT = 0, RP_COUNTDOWN, RP_PICKUP, RP_CATCH, RP_SETTLE, RP_DRIVE, RP_HOLD, RP_BRAKING, RP_DONE,
       RP_PARKED, RP_SETDOWN, RP_STOP };   /* RP_STOP: drive calibration only (slowing to a stop before the set-down) */   /* for display; the last two only in drive mode (cont) */
enum { RO_NONE = 0, RO_SUCCESS, RO_FAILED };

#define REC_KB            0.06     /* duty per degree still to go (12/5 wedge tests: 0.059-0.065 lifted 389 of 400 attempts) */
#define REC_KICK_MIN      0.30     /* the burst never starts weaker than this */
#define REC_BURST_MAX     0.60
#define REC_BURST_MS      500
#define REC_ACCEL         900.0    /* deg/s^2, forward wedge: the catch really slows the swing at ~870 (median of 61 pickups, 12/7) */
#define REC_ACCEL_BACK    1450.0   /* deg/s^2, back wedge: ~1460 (median of 56 pickups, 12/7) */
#define REC_LEAD_DEG      1.0
#define REC_KD_CATCH      0.003    /* ~6x the balance Kd: the 12/5 handovers crossed balance at 160-220 deg/s */
#define REC_CATCH_BAND    2.5
#define REC_CATCH_RATE    40.0
#define REC_CATCH_HOLD_MS 30
#define REC_CATCH_MS      1000
#define REC_OVER_DEG      4.0
#define REC_RAMP_MS       300
#define REC_STABLE_BAND   2.0
#define REC_STABLE_SPEED  1200.0
#define REC_STABLE_MS     800
#define REC_SETTLE_MS     6000
#define REC_DRIVE_SPEED   800.0    /* edges/s, well under the runaway guard (2500) */
#define REC_DRIVE_S       3.0
#define REC_HOLD_MS       2000
#define REC_STILL_MS      1000
#define REC_STILL_RATE    5.0
#define REC_MIN_DEV_DEG   3.0
#define REC_COUNTDOWN_MS  1500
#define REC_SETDOWN_DEG   3.0      /* drive mode: let go this far from theta0 (the wedges touch at about 4-5 deg, 12/7 falls) */
#define REC_SETDOWN_RATE  6.0      /* deg/s: how fast the lean toward the wedge grows */
#define REC_SETDOWN_MS    2500     /* let go anyway after this long */
#define REC_CONT_SETTLE_MS 1500
#define REC_RETRIES       3        /* automatic new get-up attempts after a failed one, per attempt the user starts */
/* Drive calibration (Josue 12/7). A cycle: parked on a wedge -> drives straight off it (no get-up burst: the balance PID
 * and the speed command do it, Josue 12/7) AWAY from that wedge for
 * drive_ms (at least 5 s) with falls ignored, counting every time the pitch reaches the wedge threshold (max lean) ->
 * STOP (speed command 0 until the wheels are slow) -> slow set-down onto the wedge it was driving toward -> parked, and the
 * next cycle drives the other way. At the end of each drive the caller judges it (cal_evaluate) and changes the gains of
 * that driving direction; a direction is done after CAL_CLEAN_NEEDED clean drives in a row. */
#define REC_CAL_DRIVE_S     5.0
#define REC_CAL_SETDOWN_RATE 3.0   /* deg/s: "drop down slowly" */
#define REC_CAL_SETDOWN_MS  4000
#define REC_CAL_STOP_SPEED  300.0  /* edges/s: slow enough to set down ... */
#define REC_CAL_STOP_MS     300    /* ... for this long */
#define REC_CAL_STOP_MAX_MS 2500   /* set down anyway after this */
#define REC_CATCH_NEAR_DEG  2.0    /* motors off after a fall and the pitch is back within this of theta0: someone has caught it (the wedges are further out) */
#define REC_CAL_HOLD_MS     1500   /* stage 1: how long it stands still (scored) after it has stabilized */
#define CAL_CLEAN_NEEDED    2
#define REC_LIFT_MS         3000   /* Hold + drive with no burst: up off the wedge within this, or NO_LIFT */
#define CAL_CROSS_DEG       0.5    /* pitch - target must pass this far to the other side to count as a swing */
#define CAL_OSC_HZ          2.0    /* swings per second above this = oscillating */
#define CAL_KP_FRAC         0.10   /* Kp change per judged drive */
#define CAL_KD_STEP         0.0005
#define CAL_GAIN_STEP       0.0005 /* the gains are rounded to the window's step */
#define REC_RETRY_STILL_MS 600     /* drive mode: still on the wedge this long before an automatic retry */    /* drive mode: SETTLE gives way to DRIVE after this, steady or not */

/* The get-up values for one wedge. The two wedges sit at very different distances from balance (12/7: forward about
 * +5 deg, back about -11 deg), so each side has its own set. */
typedef struct { double kick_min, kb, accel, lead, kd_catch; } rec_pick_t;

/* What one calibration drive did (filled by recover_step while it drives). */
typedef struct {
    int    hits, hit_fwd, hit_back;  /* times the pitch reached the wedge threshold (max lean from theta0), and on which side */
    int    in_hit;                   /* currently past the threshold */
    int    up;                       /* it has come up off the wedge (inside max lean - 0.5): touches count only from then on */
    int    cross, sgn;               /* swings of (pitch - target) across +/-CAL_CROSS_DEG, and the side it was last on */
    double secs, peak_dev;           /* drive length, largest |pitch - theta0| */
    double err_sum;  int n;          /* for the mean (pitch - target) */
    int    cut;                      /* the drive was cut short (fall, runaway), also during the slow-down or stop */
    rw_acc_t rw;                     /* reward terms (reward.h), accumulated once it is up */
} cal_stats_t;
typedef struct { double kp, ki, kd, kv, kvr; } gainset_t;   /* one driving gain set */
typedef struct { int clean, done, cycles; } cal_dir_t;       /* per driving direction */
enum { CAL_CLEAN = 0, CAL_SAG, CAL_OSC, CAL_FROZEN, CAL_LEARN };
/* Judge one drive and change g if it touched the threshold: oscillating (fast swings) -> Kp down 10 %, Kd up 0.0005;
 * otherwise (sagging, the PID too weak) -> Kp up 10 %. Clean -> no change, one more clean in a row. Returns CAL_*. */
int  cal_evaluate(cal_dir_t *d, gainset_t *g, const cal_stats_t *s);
const char *cal_result_name(int res);

typedef struct {
    /* settings (may change at any time) */
    double kb, kick_min, burst_max;  int burst_ms;      /* kb, kick_min, accel, lead, kd_catch: FORWARD wedge */
    double accel, lead;
    double kd_catch, catch_band, catch_rate;  int catch_ms, ramp_ms;
    rec_pick_t back;                /* the same five for the BACK wedge (recover_init copies the forward defaults) */
    double over_deg;
    double stable_band, stable_speed;  int stable_ms, settle_ms;
    double drive_speed;  int drive_ms, hold_ms;
    int    still_ms, countdown_ms;
    double still_rate, min_dev;
    int    cont;                    /* 1 = drive mode (see above) */
    double setdown_deg, setdown_rate;  int setdown_ms;
    int    retries;                 /* see Retries above */
    int    tries_left;              /* set by the caller when the user starts a get-up */

    /* inputs for drive mode, set by the caller before each pass */
    double user_speed;              /* edges/s: the sticks' speed target, used in DRIVE */
    int    pickup_req, setdown_req; /* one-shot requests (A on a wedge, B); recover_step clears them */

    /* state (read-only for the caller) */
    int    state, phase;            /* RS_*, and RP_* for display */
    int    side;                    /* -1 = back wedge, +1 = forward wedge, 0 = not known yet */
    int    last_side;               /* side of the latest get-up; kept through resets (for the fall log) */
    double rest_pitch;              /* pitch it sat at on the wedge */
    long   t_state, t_still, t_catch_end, t_phase0, t_ok;   /* -1 = not counting */
    int    run_sub;                 /* RP_SETTLE, RP_DRIVE or RP_HOLD while balancing */
    double peak_rate, reach;        /* peak rate toward balance in the burst; furthest past balance (deg, toward balance positive) */
    long   burst_ms_used;
    int    finished, outcome;       /* finished = 1 once the attempt is over (outcome RO_*) */
    int    handover_set;
    double ho_rate, ho_dist, ho_speed;   /* at the burst -> catch handover: rate toward balance, degrees still to go, wheel speed */
    int    sd_side;                 /* set-down: -1 back wedge, +1 forward wedge */
    int    refused;                 /* drive mode: 1 = the last A on a wedge was refused (not still, or not on a wedge) */
    int    n_pickups, n_good;       /* drive mode: pickups tried, pickups that reached DRIVE */
    int    auto_pending;            /* drive mode: an automatic retry is waiting for the robot to be still on a wedge */
    int    n_retries;               /* automatic retries started (both modes) */
    int    retried;                 /* 1 on the pass a failure turned into a retry (for the caller's message) */
    int    direct;                  /* caller: 1 = no get-up burst; from a wedge the balance PID simply drives off it
                                       (Hold + drive and Drive calibrate, "Get up with a burst first" box off) */
    int    lifting;                 /* Hold + drive, direct: driving up off the wedge, falls not yet checked */
    /* drive calibration (cal = 1, with cont = 1) */
    int    cal;
    int    cal_dir;                 /* +1 driving forward (got up off the back wedge), -1 driving back */
    int    cal_drove;               /* a drive happened since the last get-up started */
    int    cal_ready;               /* 1 = a drive just ended: cal_st is complete for cal_dir (the caller judges it and clears this) */
    int    cal_done[2];             /* caller: driving [0] backward / [1] forward is finished (the learner is done) */
    int    blocked_done;            /* set when a drive was refused because its direction is finished (the caller prints it and clears it) */
    int    catch_arm;               /* a calibration fall just parked it: watching for a hand catch (pitch back near theta0 with the motors off) */
    double caught_dev;              /* pitch - theta0 when the catch was seen */
    int    caught;                  /* set when a catch was seen (the caller logs it and clears it) */
    int    cal_stage;               /* caller: 1 = stand still after getting up, 2 and 3 = drive (reward.h) */
    double wind_s[2];               /* caller: slow-down time per drive direction ([0] backward, [1] forward): the speed command ramps to 0 over the last wind_s of the drive */
    int    cal_judged;              /* this drive has been judged (cal_ready was raised): a later set-down brake must not judge it again */
    int    cal_stop;                /* caller: both directions done, finish at the next park */
    int    cal_cancel;              /* B: no automatic get-up until A */
    cal_stats_t cal_st;
} recover_t;

void recover_init(recover_t *r);
void recover_reset(recover_t *r);   /* a new attempt: back to WAIT (keeps the settings) */
/* One pass (call every LOOP_MS_DT). f and c are the caller's fall guard and balance controller; c holds the normal
 * gains, which are borrowed (Kd, Kv) during the catch and restored before the call returns. */
void recover_step(recover_t *r, fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out);
const char *recover_phase_name(int phase);
int  recover_phase(const recover_t *r, const fall_t *f);   /* RP_* for display */
int  recover_balancing(const recover_t *r, const fall_t *f);   /* 1 = upright under the balance PID (SETTLE or DRIVE) */
rec_pick_t recover_pick(const recover_t *r, int side);       /* the get-up values for a side: -1 back wedge, otherwise forward */

#endif
