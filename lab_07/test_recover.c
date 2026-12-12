/* Off-robot check of recover_ctrl.c: scripted measurements and a toy plant, no hardware.  make check_recover */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "recover_ctrl.h"

static int fails = 0, checks = 0;
#define CHECK(cond, msg) do { checks++; if (!(cond)) { fails++; printf("FAIL: %s\n", msg); } else printf("ok:   %s\n", msg); } while (0)

static long t;
static int saw_fell;   /* any pass since the last clear flagged a fall */
static ctrl_t c; static fall_t f; static recover_t r; static fall_in_t in; static fall_out_t o;

static void fresh(void)
{
    ctrl_init(&c); c.theta0 = 0.0; c.stop_fwd = 11.0; c.stop_back = -4.5;
    fall_init(&f); recover_init(&r);
    t = 1000; saw_fell = 0;
    in = (fall_in_t){ 0, 0, 0, 0, 0, 0 };
}
static void step(void) { in.t_ms = t++; recover_step(&r, &f, &c, &in, &o); if (o.fell) saw_fell = 1; }
static void run_ms(int ms) { for (int i = 0; i < ms; i++) step(); }

/* From WAIT on a wedge at pitch p, through the still wait and the countdown, to the first PICKUP pass. */
static void to_pickup(double p)
{
    in.pitch = p; in.rate = 0; in.speed = 0;
    run_ms(REC_STILL_MS + 5);
    run_ms(REC_COUNTDOWN_MS + 5);
}

/* ---- toy plant (NOT a model of the robot): inverted pendulum about theta0 with wedge stops, wheel speed first order ---- */
typedef struct { double th, w, v, th_back, th_fwd; } toy_t;
static void toy_step(toy_t *p, double duty, double dt)
{
    const double G = 120.0, B = 9000.0;          /* 1/s^2, deg/s^2 per duty */
    /* +duty (wheels forward) pushes the pitch DOWN (body rotates back); -duty (wheels back) pushes it UP */
    double acc = G * (p->th - c.theta0) - B * duty;
    p->w += acc * dt;
    p->th += p->w * dt;
    if (p->th < p->th_back) { p->th = p->th_back; if (p->w < 0) p->w = 0; }
    if (p->th > p->th_fwd)  { p->th = p->th_fwd;  if (p->w > 0) p->w = 0; }
    p->v += ((6073.0 * duty) - p->v) / 0.040 * dt;
}

int main(void)
{
    /* ---- side detection and the wait ---- */
    fresh();
    in.pitch = 0.5; run_ms(3000);
    CHECK(r.state == RS_WAIT && !o.live, "near balance, not on a wedge: stays in WAIT, motors off");
    fresh(); in.pitch = -7.0; in.rate = 20; run_ms(3000);
    CHECK(r.state == RS_WAIT, "moving (not still) on a wedge: stays in WAIT");
    fresh(); in.pitch = -7.0; in.rate = 0; run_ms(REC_STILL_MS - 20);
    CHECK(r.state == RS_WAIT && !o.live, "still on the wedge for less than still_ms: WAIT");
    run_ms(40);
    CHECK(r.state == RS_COUNTDOWN && r.side == -1 && fabs(r.rest_pitch + 7.0) < 1e-9, "still long enough: BACK wedge recognised, countdown");
    in.pitch = -3.0; step();
    CHECK(r.state == RS_WAIT, "picked up during the countdown: back to WAIT");
    fresh(); in.pitch = 8.0; run_ms(REC_STILL_MS + 20);
    CHECK(r.state == RS_COUNTDOWN && r.side == 1, "FORWARD wedge recognised");

    /* ---- pickup burst direction, strength, handover ---- */
    fresh(); to_pickup(-7.0);
    CHECK(r.state == RS_PICKUP, "countdown over: PICKUP");
    step();
    CHECK(o.live && o.left < 0.0 && o.right < 0.0, "back wedge: burst drives the wheels BACK (negative duty)");
    CHECK(fabs(o.left - (-fmin(fmax(REC_KB * 7.0, REC_KICK_MIN), REC_BURST_MAX))) < 1e-9, "burst duty = kb x degrees to go (above the kick minimum)");
    in.pitch = -1.0; in.rate = 0; step();
    CHECK(fabs(o.left) >= REC_KICK_MIN - 1e-9, "burst never weaker than the kick minimum");
    fresh(); to_pickup(8.0); step();
    CHECK(o.left > 0.0 && o.right > 0.0, "forward wedge: burst drives the wheels FORWARD (positive duty)");
    fresh(); c.max_duty = 0.35; to_pickup(-9.0); step();
    CHECK(fabs(o.left) <= 0.35 + 1e-9, "burst never above the PWM ceiling");

    /* handover: predicted stop reaches balance */
    fresh(); to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 60; step();
    CHECK(r.state == RS_PICKUP, "slow enough that it would stop short of balance: still bursting");
    in.pitch = -4.0; in.rate = 200; step();            /* 3 deg to go, 200 deg/s: predicted stop 8 deg beyond */
    CHECK(r.state == RS_CATCH && r.handover_set, "predicted to go past balance: handover to the catch on this pass");
    CHECK(fabs(r.ho_rate - 200) < 1e-9 && fabs(r.ho_dist - 4.0) < 1e-9, "handover rate and distance recorded");
    /* catch output: heavy damping. Rotating forward at 200 deg/s must give a strongly FORWARD duty from the Kd term. */
    CHECK(o.live && o.left > 0.0, "catch: forward duty to stop a forward-rotating body");
    double kd_lo = c.kd; (void)kd_lo;
    CHECK(c.kd == KD && c.kv == KV, "Kd and Kv restored after the catch pass");
    /* same situation with the normal Kd gives a much smaller duty */
    ctrl_t c2; ctrl_init(&c2); c2.theta0 = 0; c2.armed = 1; ctrl_in_t ci = { -4.0, 200, 0, 0 }; ctrl_out_t co;
    ctrl_update(&c2, &ci, &co);
    CHECK(o.left > co.left + 0.2, "catch duty is well above what the normal Kd would give");

    /* ---- each wedge has its own get-up values (12/7: back wedge ~11 deg from balance, forward ~5) ---- */
    fresh();
    CHECK(r.back.kb == r.kb && r.back.kick_min == r.kick_min && r.back.accel == REC_ACCEL_BACK && r.back.lead == r.lead && r.back.kd_catch == r.kd_catch,
          "back-wedge values start equal to the forward ones (brake authority: its own measured default)");
    fresh(); r.back.kb = 0.08; r.back.kick_min = 0.10; to_pickup(-7.0); step();
    CHECK(fabs(o.left - (-0.56)) < 1e-9, "back wedge: burst uses the BACK burst value (0.08 x 7 deg)");
    fresh(); r.back.kb = 0.08; to_pickup(7.0); step();
    CHECK(fabs(o.left - fmax(REC_KB * 7.0, REC_KICK_MIN)) < 1e-9, "forward wedge: burst ignores the back value");
    fresh(); r.back.lead = 3.5; to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 60; step();             /* predicted stop 3.3 deg short: inside the back lead 3.5, not the forward 1.0 */
    CHECK(r.state == RS_CATCH, "back wedge: handover uses the BACK lead");
    fresh(); r.back.lead = 3.5; to_pickup(7.0);
    in.pitch = 4.0; in.rate = -60; step();
    CHECK(r.state == RS_PICKUP, "forward wedge: handover ignores the back lead");
    fresh(); r.back.accel = 800.0; to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 60; step();             /* 4 - 60^2/1600 = 1.75 left: still bursting with lead 1.0 */
    in.pitch = -4.0; in.rate = 75; step();             /* 4 - 75^2/1600 = 0.48: hand over */
    CHECK(r.state == RS_CATCH, "back wedge: handover uses the BACK brake authority");
    fresh(); r.back.kd_catch = 0.0; to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 200; step();
    CHECK(r.state == RS_CATCH && o.left < co.left, "back wedge: catch uses the BACK catch Kd (0 here: less than the normal-Kd duty)");
    fresh(); r.back.kd_catch = 0.0; to_pickup(7.0);
    in.pitch = 4.0; in.rate = -200; step();
    CHECK(r.state == RS_CATCH && o.left < -0.2, "forward wedge: catch keeps the FORWARD catch Kd");

    /* no lift */
    fresh(); to_pickup(-7.0); in.pitch = -7.0; in.rate = 0;
    run_ms(REC_BURST_MS - 60);
    CHECK(r.state == RS_PICKUP, "burst still running before burst_ms");
    in.speed = 1500; run_ms(80); saw_fell = saw_fell || o.fell;
    CHECK(saw_fell && f.rec.reason == FALL_NOLIFT && r.outcome == RO_FAILED, "no lift in burst_ms: NO_LIFT failure");
    CHECK(f.brake_duty < 0.0 || o.done, "NO_LIFT: the brake opposes the wheel speed (wheels going forward: brake duty negative)");
    for (int i = 0; i < 2000 && !o.done; i++) { in.speed = 0; step(); }
    CHECK(o.done && o.left == 0.0, "NO_LIFT: brake ends, motors off");

    /* overshoot: past balance by over_deg during the catch */
    fresh(); to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 200; step();
    in.pitch = REC_OVER_DEG + 0.5; in.rate = 150; step();
    CHECK(o.fell && f.rec.reason == FALL_OVER, "catch: too far past balance is OVERSHOOT");
    fresh(); to_pickup(8.0);
    in.pitch = 4.0; in.rate = -200; step();
    CHECK(r.state == RS_CATCH, "forward wedge handover on the mirror image");
    in.pitch = -REC_OVER_DEG - 0.5; in.rate = -150; step();
    CHECK(o.fell && f.rec.reason == FALL_OVER, "forward wedge: OVERSHOOT on the other side");

    /* catch timeout */
    fresh(); to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 200; step();
    in.pitch = -3.5; in.rate = 90;                 /* never settles inside the catch band at a low rate */
    run_ms(REC_CATCH_MS + 5);
    CHECK(saw_fell && f.rec.reason == FALL_NOCATCH, "catch never settles: NO_CATCH");

    /* catch -> settle -> drive away from the wedge -> hold -> success */
    for (int side = -1; side <= 1; side += 2) {
        fresh(); to_pickup(side * 7.0);
        in.pitch = (side < 0 ? -4.0 : 4.0); in.rate = (side < 0 ? 200 : -200); step();
        in.pitch = 0.5; in.rate = 5; in.speed = 0;
        run_ms(REC_CATCH_HOLD_MS + 5);
        CHECK(r.state == RS_RUN && f.state == FS_BALANCE, side < 0 ? "back wedge: caught, fall guard on, balancing" : "forward wedge: caught, fall guard on, balancing");
        in.speed = 0; run_ms(REC_STABLE_MS + 50);
        CHECK(r.run_sub == RP_DRIVE, "stable for stable_ms: DRIVE starts");
        run_ms(500);
        CHECK(side < 0 ? c.speed_cmd > 100.0 : c.speed_cmd < -100.0, side < 0 ? "from the BACK wedge the speed command is FORWARD (positive)" : "from the FORWARD wedge the speed command is BACK (negative)");
        run_ms(REC_DRIVE_S * 1000 + 100);
        CHECK(r.run_sub == RP_HOLD, "drive time over: HOLD");
        run_ms(REC_HOLD_MS + 50);
        CHECK(r.finished && r.outcome == RO_SUCCESS && !o.live && o.left == 0.0, "hold over: success, motors off");
    }

    /* a fall while driving: guard brakes and the attempt fails */
    fresh(); to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 200; step();
    in.pitch = 0.5; in.rate = 5; in.speed = 0; run_ms(REC_CATCH_HOLD_MS + REC_STABLE_MS + 100);
    in.pitch = 6.0; in.speed = 2000; step();
    CHECK(o.fell && r.outcome == RO_FAILED && f.rec.reason == FALL_ANGLE, "fall guard fires during the drive: brake, FAILED");
    CHECK(c.kd == KD && c.kv == KV, "gains not left modified");

    /* never settles after the catch */
    fresh(); to_pickup(-7.0);
    in.pitch = -4.0; in.rate = 200; step();
    in.pitch = 0.5; in.rate = 5; run_ms(REC_CATCH_HOLD_MS + 5);
    in.speed = 3000;                                  /* too fast to count as settled, but not a runaway for long enough */
    run_ms(REC_SETTLE_MS - 600);
    in.speed = 1500; run_ms(1000);
    CHECK(saw_fell && (f.rec.reason == FALL_NOSTABLE || f.rec.reason == FALL_SPEED), "never settles: NOT_STABLE (or the runaway guard first)");

    /* failed IMU */
    fresh(); to_pickup(-7.0); in.pitch = 170.0; step();
    CHECK(o.imu_bad && o.left == 0.0 && o.right == 0.0, "failed IMU read: motors off, flagged");

    /* ==== drive mode (cont): the gamepad state machine ==== */
    printf("-- drive mode --\n");
    fresh(); r.cont = 1;
    in.pitch = -6.0; in.rate = 0; run_ms(REC_STILL_MS + REC_COUNTDOWN_MS + 200);
    CHECK(r.state == RS_WAIT && !o.live && recover_phase(&r, &f) == RP_PARKED, "parked on a wedge, no A: stays PARKED, motors off (no automatic pickup)");
    in.rate = 50; r.pickup_req = 1; step();
    CHECK(r.state == RS_WAIT && !o.live && r.refused, "A while still swinging: refused, stays parked");
    r.refused = 0;
    in.rate = 0; r.pickup_req = 1; step();
    CHECK(r.state == RS_PICKUP && o.live && o.left < 0.0 && r.side == -1, "A on the BACK wedge: PICKUP at once, wheels back");
    in.pitch = -4.0; in.rate = 200; step();
    CHECK(r.state == RS_CATCH, "drive mode: same handover to the catch");
    in.pitch = 0.5; in.rate = 5; in.speed = 3000;             /* never steady: drive mode still goes on to DRIVE */
    run_ms(REC_CATCH_HOLD_MS + 5);
    in.speed = 0;
    run_ms(REC_CONT_SETTLE_MS + 20);
    CHECK(r.state == RS_RUN && r.run_sub == RP_DRIVE && r.n_good == 1, "caught and settled: DRIVE (sticks)");
    r.user_speed = 1200; run_ms(800);
    CHECK(c.speed_cmd > 1100.0, "DRIVE: the speed command follows the sticks forward");
    r.user_speed = -800; run_ms(800);
    CHECK(c.speed_cmd < -700.0, "DRIVE: ... and back");
    r.user_speed = 0; run_ms(800);
    CHECK(!r.finished && r.run_sub == RP_DRIVE, "DRIVE never ends on its own");

    /* B while driving: lean onto the nearest wedge, let go, park */
    in.pitch = 0.6; in.rate = 0; in.speed = 0; r.setdown_req = 1; step();
    CHECK(r.state == RS_SETDOWN && r.sd_side == 1, "B leaning slightly forward: SET_DOWN toward the FORWARD wedge");
    run_ms(200);
    CHECK(o.live && o.co.pitch_target > c.theta0 + 0.5, "set-down: the balance target leans toward the wedge");
    CHECK(c.theta0 == 0.0 && c.kv == KV, "set-down: theta0 and Kv restored after each pass");
    in.pitch = REC_SETDOWN_DEG + 0.1; step();
    CHECK(saw_fell && f.rec.reason == FALL_USER, "set-down: lets go at the set-down lean (brake, reason SET_DOWN)");
    in.speed = 0; in.rate = 0; in.pitch = 4.5; run_ms(BRAKE_DONE_MS + 20);
    CHECK(r.state == RS_WAIT && recover_phase(&r, &f) == RP_PARKED && !o.live && !r.finished, "set-down: braked, motors off, PARKED, run not over");
    r.pickup_req = 1; step();
    CHECK(r.state == RS_PICKUP && o.left > 0.0 && r.side == 1 && r.n_pickups == 2, "A on the FORWARD wedge: PICKUP, wheels forward");

    /* B during a pickup: abort, brake, park */
    saw_fell = 0; r.setdown_req = 1; step();
    CHECK(saw_fell && f.rec.reason == FALL_USER, "B during the pickup: aborted, braking");
    in.speed = 0; run_ms(BRAKE_DONE_MS + 20);
    CHECK(r.state == RS_WAIT && !o.live, "... then parked");

    /* a fall while driving parks it, and holding it upright arms it again */
    fresh(); r.cont = 1;
    in.pitch = 0.0; in.rate = 0; run_ms(ARM_HOLD_MS + 5);
    CHECK(r.state == RS_RUN && r.run_sub == RP_DRIVE && o.live, "parked but held upright: arms the normal way and drives");
    saw_fell = 0; in.pitch = 6.5; in.rate = 100; step();
    CHECK(saw_fell && r.outcome == RO_FAILED, "drive mode: a fall is braked");
    in.speed = 0; in.rate = 0; run_ms(BRAKE_DONE_MS + 20);
    CHECK(r.state == RS_WAIT && !r.finished && !o.live, "drive mode: after the fall brake it is PARKED, not finished");
    r.setdown_req = 1; step();
    CHECK(r.state == RS_WAIT && !o.live, "B while parked does nothing");

    /* ==== retries ==== */
    printf("-- retries --\n");
    fresh(); r.tries_left = 3;                                 /* Wedge recover: Start sets tries_left */
    for (int k = 1; k <= 3; k++) {
        saw_fell = 0;
        to_pickup(-7.0);                                       /* still + countdown, then the burst */
        in.pitch = -7.0; in.rate = 0; in.speed = 0; run_ms(REC_BURST_MS + 5);   /* never lifts: NO_LIFT */
        run_ms(BRAKE_DONE_MS + 20);
        char m[120]; snprintf(m, sizeof m, "Wedge recover, failure %d: brake, then back to WAIT (retries left %d)", k, 3 - k);
        CHECK(saw_fell && r.state == RS_WAIT && !r.finished && r.tries_left == 3 - k && r.n_retries == k, m);
    }
    saw_fell = 0; to_pickup(-7.0); run_ms(REC_BURST_MS + 5); run_ms(BRAKE_DONE_MS + 20);
    CHECK(saw_fell && r.state == RS_RUN && r.outcome == RO_FAILED && o.done == 0 && r.tries_left == 0, "Wedge recover, 4th failure with no retries left: the attempt is over (FAILED)");

    fresh(); r.drive_ms = 0; to_pickup(-7.0);                  /* drive time 0: get up, settle, hold still, success */
    in.pitch = -4.0; in.rate = 200; step();
    in.pitch = 0.5; in.rate = 5; in.speed = 0; run_ms(REC_CATCH_HOLD_MS + 5);
    run_ms(REC_STABLE_MS + 50); run_ms(5);
    CHECK(r.run_sub == RP_HOLD && fabs(c.speed_cmd) < 1e-9, "drive time 0: straight from SETTLE to HOLD, speed command stays 0");
    run_ms(REC_HOLD_MS + 50);
    CHECK(r.finished && r.outcome == RO_SUCCESS, "drive time 0: holds still, success");

    fresh(); r.cont = 1;                                       /* drive mode: up, then a fall: automatic retry */
    in.pitch = -6.0; in.rate = 0; r.pickup_req = 1; r.tries_left = 3; step();
    in.pitch = -4.0; in.rate = 200; step();
    in.pitch = 0.5; in.rate = 5; run_ms(REC_CATCH_HOLD_MS + 5); run_ms(REC_CONT_SETTLE_MS + 20);
    CHECK(r.run_sub == RP_DRIVE, "drive mode: up and driving");
    saw_fell = 0; in.pitch = 6.0; in.rate = 100; step();
    in.speed = 0; in.rate = 0; run_ms(BRAKE_DONE_MS + 20);
    CHECK(saw_fell && r.state == RS_WAIT && r.auto_pending && r.tries_left == 2, "drive mode: fell onto a wedge, parked with an automatic retry pending");
    run_ms(REC_RETRY_STILL_MS - 50);
    CHECK(r.state == RS_WAIT && !o.live, "... waits until it has been still on the wedge for a moment");
    run_ms(100);
    CHECK(r.state == RS_PICKUP && o.live && o.left > 0.0 && r.n_pickups == 2, "... then gets up by itself (forward wedge: wheels forward)");
    r.setdown_req = 1; step(); in.speed = 0; run_ms(BRAKE_DONE_MS + 20);
    CHECK(r.state == RS_WAIT && !r.auto_pending && r.tries_left == 0, "B: aborted and parked, no automatic retry after it");
    run_ms(REC_RETRY_STILL_MS + 500);
    CHECK(r.state == RS_WAIT && !o.live, "... and it stays parked");

    fresh(); r.cont = 1;                                       /* retries used up: stays parked */
    in.pitch = -6.0; in.rate = 0; r.pickup_req = 1; r.tries_left = 0; step();
    in.pitch = -6.0; run_ms(REC_BURST_MS + 5); in.speed = 0; run_ms(BRAKE_DONE_MS + 20);
    run_ms(REC_RETRY_STILL_MS + 500);
    CHECK(r.state == RS_WAIT && !r.auto_pending && !o.live, "drive mode, no retries left: NO_LIFT then parked, waits for A");

    /* ==== dynamic fall guard ==== */
    printf("-- dynamic fall guard --\n");
    #define BAL() do { ctrl_init(&c); c.theta0 = 0.0; c.use_stops = 0; fall_init(&f); f.dyn = 1; f.fall_deg = 4.0; f.max_lean = 0.0; \
                       c.armed = 1; fall_begin(&f, t); saw_fell = 0; } while (0)
    #define FSTEP() do { in.t_ms = t++; fall_step(&f, &c, &in, &o); if (o.fell) saw_fell = 1; } while (0)
    BAL(); c.speed_cmd = 0; in.speed = -1667; in.pitch = 6.0; in.rate = 0; FSTEP();   /* speed loop asks for +3 deg of lean */
    CHECK(!saw_fell && fabs(o.co.pitch_target - 3.0) < 0.01, "6 deg from theta0 but 3 from a +3 deg target: no fall (the static guard would fall)");
    BAL(); in.speed = 0; in.pitch = 4.5; in.rate = -50; FSTEP();
    CHECK(!saw_fell, "4.5 deg off the target but swinging back at 50 deg/s: let off");
    BAL(); in.speed = 0; in.pitch = 4.5; in.rate = 0; FSTEP();
    CHECK(saw_fell && f.rec.reason == FALL_ANGLE, "4.5 deg off the target and not coming back: ANGLE");
    BAL(); in.speed = 0; in.pitch = 6.5; in.rate = -50; FSTEP();
    CHECK(saw_fell && f.rec.reason == FALL_ANGLE, "past fall angle + 2: ANGLE even while swinging back");
    BAL(); f.max_lean = 4.0; in.speed = -1667; in.pitch = 4.5; in.rate = 0; FSTEP();
    CHECK(saw_fell && f.rec.reason == FALL_LEAN, "past max lean from theta0, whatever the target: LEAN");
    BAL(); c.speed_cmd = 2000; in.speed = 3000; in.pitch = 0.0; in.rate = 0;
    for (int i = 0; i < FALL_RUN_MS + 50 && !saw_fell; i++) { c.speed_cmd = 2000; in.pitch = c.kv * (2000 - 3000); FSTEP(); }
    CHECK(!saw_fell, "3000 edges/s with a 2000 command: not a runaway (dynamic guard compares with the command)");
    BAL(); c.speed_cmd = 0; in.speed = -3000;
    for (int i = 0; i < FALL_RUN_MS + 50 && !saw_fell; i++) { c.speed_cmd = 0; in.pitch = c.kv * 3000 > c.kv_range ? c.kv_range : c.kv * 3000; FSTEP(); }
    CHECK(saw_fell && f.rec.reason == FALL_SPEED, "3000 edges/s off a 0 command: SPEED");

    /* ---- toy plant: informational only ---- */
    for (int side = -1; side <= 1; side += 2) {
        fresh();
        toy_t p = { side * 7.0, 0, 0, -7.0, 7.0 };
        double peak_past = -99;
        char phase_log[400] = ""; int last = -1;
        for (int i = 0; i < 14000; i++) {
            in.t_ms = t++; in.pitch = p.th; in.rate = p.w; in.speed = p.v; in.count = 0;
            recover_step(&r, &f, &c, &in, &o);
            int ph = recover_phase(&r, &f);
            if (ph != last) { char b[40]; snprintf(b, sizeof b, " %s@%d", recover_phase_name(ph), i); if (strlen(phase_log) + strlen(b) < sizeof phase_log) strcat(phase_log, b); last = ph; }
            toy_step(&p, o.left, 0.001);
            double past = (side < 0 ? p.th : -p.th);
            if (past > peak_past) peak_past = past;
            if (r.finished || o.done) break;
        }
        printf("      toy plant, %s wedge:%s | outcome %s%s%s | reach %.1f deg past balance, handover rate %.0f deg/s at %.1f deg to go\n",
               side < 0 ? "back" : "forward", phase_log, r.outcome == RO_SUCCESS ? "SUCCESS" : "FAILED",
               r.outcome == RO_FAILED ? " " : "", r.outcome == RO_FAILED ? fall_reason_name(f.rec.reason) : "", r.reach, r.ho_rate, r.ho_dist);
    }

    /* ==== drive calibration ==== */
    printf("-- drive calibration --\n");
    {
        cal_dir_t d = { 0, 0, 0 }; gainset_t g = { 0.037, 0.034, 0.0005, 0.0011, 2.0 };
        cal_stats_t s; memset(&s, 0, sizeof s); s.secs = 5.0;
        s.hits = 1; s.cross = 4;                       /* 0.4 swings/s: a slow sag */
        int res = cal_evaluate(&d, &g, &s);
        CHECK(res == CAL_SAG && fabs(g.kp - 0.0405) < 1e-9 && g.kd == 0.0005, "touched, slow: SAG, Kp up 10 % to the 0.0005 step (0.037 -> 0.0405), Kd kept");
        s.cross = 30;                                  /* 3 swings/s: oscillating */
        res = cal_evaluate(&d, &g, &s);
        CHECK(res == CAL_OSC && fabs(g.kp - 0.0365) < 1e-9 && fabs(g.kd - 0.0010) < 1e-9, "touched, fast swings: OSC, Kp down 10 %, Kd up 0.0005");
        CHECK(g.ki == 0.034 && g.kv == 0.0011 && g.kvr == 2.0, "Ki, Kv and the speed loop limit are never changed");
        s.hits = 0;
        res = cal_evaluate(&d, &g, &s);
        CHECK(res == CAL_CLEAN && d.clean == 1 && !d.done, "first clean drive: 1 in a row, not done");
        s.hits = 2; cal_evaluate(&d, &g, &s);
        CHECK(d.clean == 0, "a touched drive resets the clean count");
        s.hits = 0; cal_evaluate(&d, &g, &s); cal_evaluate(&d, &g, &s);
        CHECK(d.done && d.clean == CAL_CLEAN_NEEDED, "2 clean in a row: done");
        double kp_done = g.kp; s.hits = 5;
        res = cal_evaluate(&d, &g, &s);
        CHECK(res == CAL_FROZEN && g.kp == kp_done, "done direction: values kept even if a later drive touches");
    }
    fresh(); c.use_stops = 0;
    r.cont = r.cal = 1; r.direct = 1; r.auto_pending = 1; r.tries_left = r.retries; r.drive_ms = 5000; f.max_lean = 4.0;
    in.pitch = -10.0; in.rate = 0; in.speed = 0;
    run_ms(REC_RETRY_STILL_MS + 5);
    CHECK(r.state == RS_RUN && r.run_sub == RP_SETTLE && r.cal_dir == 1 && r.side == -1, "calibrate: still on the back wedge: gets up and STABILIZES first (no get-up burst)");
    run_ms(200);
    CHECK(fabs(c.speed_cmd) < 1.0 && f.no_detect == 1 && o.live, "calibrate: motors live from the wedge, speed command 0 while stabilizing, falls ignored until up");
    CHECK(r.cal_st.hits == 0 && !r.cal_st.up, "calibrate: sitting on the wedge at the start is not a touch");
    in.pitch = 0.2; in.rate = 5; in.speed = 0; run_ms(REC_STABLE_MS - 300);
    CHECK(r.run_sub == RP_SETTLE && fabs(c.speed_cmd) < 1.0, "calibrate: up but not yet stable for stable_ms: still no takeoff");
    run_ms(500);
    CHECK(r.run_sub == RP_DRIVE && r.cal_drove && r.cal_st.secs < 0.3, "calibrate: stable: TAKEOFF, the drive starts and its score starts empty");
    long t_takeoff = r.t_phase0;
    run_ms(800);
    CHECK(r.cal_st.up && c.speed_cmd > 100.0, "calibrate: drives FORWARD after takeoff, drive scoring running");
    saw_fell = 0; in.pitch = 4.5; in.rate = 0; run_ms(150);
    CHECK(!saw_fell && f.state == FS_BALANCE && o.live, "calibrate: past Max lean during the drive: no fall, keeps driving");
    in.pitch = 0.2; run_ms(100);
    CHECK(r.cal_st.hits == 1 && r.cal_st.hit_fwd == 1 && !r.cal_ready, "calibrate: the touch is counted, judged only at the end of the drive");
    run_ms(5000 - 1050 + 5);
    CHECK(r.run_sub == RP_STOP && r.t_phase0 - t_takeoff >= 5000 && r.t_phase0 - t_takeoff < 5100, "calibrate: the drive lasted drive_ms counted from TAKEOFF, not from the get-up");
    CHECK(!r.cal_ready && r.run_sub == RP_STOP, "calibrate: drive time over: STOPPING, judged only once it has stopped (the stop is scored too)");
    in.speed = 0;
    run_ms(2);
    CHECK(f.no_detect == 0, "calibrate: fall guard back on after the drive");
    run_ms(REC_CAL_STOP_MS + 5);
    CHECK(r.cal_ready, "calibrate: stopped: ready to judge");
    r.cal_ready = 0;
    CHECK(r.state == RS_SETDOWN && r.sd_side == 1, "calibrate: stopped, sets down on the FORWARD wedge (the one it drove toward)");
    in.pitch = 3.2; step();
    run_ms(BRAKE_DONE_MS + 30);
    CHECK(r.state == RS_WAIT && r.auto_pending && !r.finished, "calibrate: set down, parked, next cycle armed");
    in.pitch = 5.0; in.rate = 0; run_ms(REC_RETRY_STILL_MS + 5);
    CHECK(r.state == RS_RUN && r.run_sub == RP_SETTLE && r.side == 1 && r.cal_dir == -1, "calibrate: gets up off the FORWARD wedge, will drive BACK after stabilizing");
    run_ms(REC_LIFT_MS + 300);
    CHECK(!r.cal_ready && r.run_sub != RP_DRIVE && r.cal_st.hits == 0 && f.rec.reason == FALL_NOLIFT, "calibrate: never came up off the wedge before takeoff: a failed get-up, not judged as a drive");
    /* stages and the slow-down */
    fresh(); c.use_stops = 0; r.cont = r.cal = 1; r.direct = 1; r.auto_pending = 1; r.tries_left = r.retries; r.drive_ms = 4000; f.max_lean = 4.0;
    r.cal_stage = 1; in.pitch = -10.0; in.rate = 0; in.speed = 0; run_ms(REC_RETRY_STILL_MS + 5);
    in.pitch = 0.2; run_ms(1500);
    CHECK(r.state == RS_RUN && r.run_sub == RP_DRIVE && fabs(c.speed_cmd) < 1.0 && r.cal_st.up, "stage 1: gets up, stabilizes and stands: speed command 0, scored from the get-up on");
    run_ms(REC_CAL_HOLD_MS + 50);
    CHECK(r.run_sub == RP_STOP, "stage 1: the standing hold ends after REC_CAL_HOLD_MS (not the drive time)");
    fresh(); c.use_stops = 0; r.cont = r.cal = 1; r.direct = 1; r.auto_pending = 1; r.tries_left = r.retries; r.drive_ms = 4000; f.max_lean = 4.0;
    r.cal_stage = 2; r.wind_s[0] = r.wind_s[1] = 1.0; in.pitch = -10.0; in.rate = 0; in.speed = 0; run_ms(REC_RETRY_STILL_MS + 5);
    in.pitch = 0.2; run_ms(1500);
    double full = c.speed_cmd;
    CHECK(full > 100.0, "stage 2: drives forward off the back wedge");
    in.speed = full; run_ms(2800);   /* about 0.5 s left of the 4 s drive, inside a 1 s slow-down */
    CHECK(c.speed_cmd < 0.7 * full && c.speed_cmd > 0.0, "slow-down: the speed command is ramping down in the last wind_s seconds");
    run_ms(700);
    CHECK(r.run_sub == RP_STOP && !r.cal_ready, "slow-down over: stop phase, still being scored");
    in.pitch = 6.5; in.speed = 300; run_ms(40);   /* tips during the stop */
    in.speed = 0; run_ms(BRAKE_DONE_MS + 100);
    CHECK(r.cal_st.cut && r.cal_st.hits >= 1 && r.cal_ready, "a fall during the stop counts as cut short and is judged");
    /* B pauses; A resumes; cal_stop finishes at the next park */
    fresh(); c.use_stops = 0; r.cont = r.cal = 1; r.direct = 1; r.auto_pending = 1; r.tries_left = r.retries;
    in.pitch = -10.0; r.setdown_req = 1; step();
    run_ms(REC_RETRY_STILL_MS + 50);
    CHECK(r.state == RS_WAIT && r.cal_cancel && !r.auto_pending, "calibrate: B pauses it on the wedge");
    r.pickup_req = 1; step();
    CHECK(r.state == RS_RUN && r.run_sub == RP_SETTLE && !r.cal_cancel, "calibrate: A resumes it (gets up off the wedge)");
    fresh(); r.cont = r.cal = 1; r.direct = 1; r.cal_stop = 1; in.pitch = -10.0; step();
    CHECK(r.finished && r.outcome == RO_SUCCESS, "calibrate: both directions done: finishes when parked");

    /* "Get up with a burst first" on: calibration uses the Wedge recover get-up */
    fresh(); c.use_stops = 0; r.cont = r.cal = 1; r.direct = 0; r.auto_pending = 1; r.tries_left = r.retries;
    in.pitch = -10.0; in.rate = 0; in.speed = 0; run_ms(REC_RETRY_STILL_MS + 5);
    CHECK(r.state == RS_PICKUP, "calibrate with the burst box on: gets up with the burst first");
    /* Hold + drive with no burst: A on a wedge just drives off it */
    fresh(); c.use_stops = 0; r.cont = 1; r.direct = 1; f.max_lean = 4.0; f.dyn = 1; f.fall_deg = 4.0;
    in.pitch = -10.0; in.rate = 0; in.speed = 0; step();
    r.pickup_req = 1; step();
    CHECK(r.state == RS_RUN && r.run_sub == RP_DRIVE && r.lifting, "Hold + drive, no burst: A on the wedge: balance PID live at once, no PICKUP");
    saw_fell = 0; run_ms(1000);
    CHECK(!saw_fell && o.live, "Hold + drive, no burst: still on the wedge for 1 s: no fall while lifting");
    in.pitch = 0.3; in.rate = 0; run_ms(20);
    f.no_detect = 0; run_ms(5);   /* the caller resets no_detect every pass */
    CHECK(!r.lifting && f.no_detect == 0 && r.n_good == 1, "Hold + drive, no burst: up off the wedge: lifting over, fall guard back on");
    fresh(); c.use_stops = 0; r.cont = 1; r.direct = 1; f.max_lean = 4.0;
    in.pitch = -10.0; in.rate = 0; in.speed = 0; step(); r.pickup_req = 1; step();
    saw_fell = 0; run_ms(REC_LIFT_MS + 5);
    CHECK(saw_fell && f.rec.reason == FALL_NOLIFT, "Hold + drive, no burst: not up within 3 s: NO_LIFT, brake, park");

    printf("\n%d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
