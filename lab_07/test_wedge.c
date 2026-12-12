/* Off-robot check of the wedge test sequence (wedge_core.c). No hardware, no motors: fake pitch, rate and speed
 * are fed in 1 ms steps and the sequence, the burst sizes and signs, the fall rule, the 15 s reset window and the
 * results are checked. Run: make check_wedge */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "wedge_core.h"

static int fails = 0, checks = 0;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static wedge_t W;
static long T = 0;
static double P = 0, R = 0, V = 0;
static wedge_out_t O;
static int opens, closes, results_seen;
static double first_burst_duty, last_burst_duty;
static int burst_passes;
static int follow_cmd = 0;     /* 1 = the fake wheels run exactly at the controller's speed command */
static int lift_at = 150;      /* the fake robot rises off the wedge on this burst pass (0 = it never lifts) */

static void reset_counters(void) { opens = closes = results_seen = 0; first_burst_duty = last_burst_duty = 0; burst_passes = 0; }

static void tick1(int start, int stop, int imu_fail)
{
    if (follow_cmd) V = W.c.speed_cmd;
    wedge_in_t in = { T, P, R, V, start, stop, imu_fail };
    wedge_step(&W, &in, &O);
    if (O.open_log) opens++;
    if (O.close_log) closes++;
    if (O.new_result >= 0) results_seen++;
    if (O.phase == 0) {
        if (burst_passes == 0) first_burst_duty = O.burst_duty;
        last_burst_duty = O.burst_duty;
        burst_passes++;
        if (lift_at && burst_passes == lift_at) P = wedge_cur_side(&W) == SIDE_BACK ? W.wedge_back + 3.5 : W.wedge_fwd - 3.5;
        CHECK(O.left == O.right && O.left == O.burst_duty, "burst duty not on both wheels");
    }
    T++;
}
static void run(long ms) { for (long i = 0; i < ms; i++) tick1(0, 0, 0); }
static void start(void) { tick1(1, 0, 0); }

/* advance until a state is reached (at most max_ms); returns 1 if reached */
static int until_state(int st, long max_ms) { for (long i = 0; i < max_ms; i++) { if (W.state == st) return 1; tick1(0, 0, 0); } return W.state == st; }

static int to_burst(double rest)
{
    P = rest;
    burst_passes = 0;                                /* so the fake robot lifts again on this burst */
    long lim = 30000;
    while (O.phase != 0 && W.state != WS_DONE && lim-- > 0) tick1(0, 0, 0);
    return O.phase == 0;
}

static void fresh(int side_mode)
{
    wedge_init(&W);
    W.wedge_back = -12.4; W.wedge_fwd = 12.0;
    W.start_amp = 0.50;                          /* the sequence arithmetic is checked from 0.50 (the program default is 0.25) */
    W.prop_mode = 0;                             /* fixed bursts here; the scaled burst has its own checks below */
    W.burst_ms = 300;
    W.run_ms = 0;                                /* runaway guard off here; it has its own checks (22b) */
    follow_cmd = 0;
    lift_at = 150;                               /* it lifts on burst pass 150, so the burst lasts 150 ms */
    W.side_mode = side_mode;
    T = 0; P = 0; R = 0; V = 0;
    reset_counters();
}

int main(void)
{
    char buf[4000];
    /* 1. Start refused without wedge angles, and with silly ones */
    wedge_init(&W);
    start();
    CHECK(W.state == WS_IDLE, "started without wedge angles");
    W.wedge_back = -2.0; W.wedge_fwd = 2.0;
    start();
    CHECK(W.state == WS_IDLE, "started with wedges that do not bracket the balance angle");

    /* 2. Back wedge: ready -> countdown -> burst -0.50 for 150 ms -> balance */
    fresh(SIDES_BACK);
    start();
    CHECK(W.state == WS_READY, "no READY after Start");
    P = -12.4;
    run(500);
    CHECK(W.state == WS_READY, "left READY before READY_MS");
    run(700);
    CHECK(W.state == WS_COUNTDOWN, "no COUNTDOWN after sitting still on the wedge (state %d)", W.state);
    run(1800);
    CHECK(W.state == WS_COUNTDOWN && !wedge_active(&W), "motors live during the countdown");
    CHECK(O.left == 0.0 && O.right == 0.0, "duty during countdown");
    run(200);
    CHECK(W.state == WS_BURST || W.state == WS_BALANCE, "no burst after the countdown (state %d)", W.state);
    CHECK(opens == 1, "open_log count %d", opens);
    CHECK(fabs(first_burst_duty + 0.50) < 1e-9, "first burst duty %g, wanted -0.50 on the back wedge", first_burst_duty);
    CHECK(burst_passes >= 148 && burst_passes <= 152, "burst lasted %d passes, wanted about 150", burst_passes);
    CHECK(W.state == WS_BALANCE, "not balancing after the burst");
    run(5);
    CHECK(O.phase == 1 && O.left < 0.0, "balance phase output %g phase %d (pitch -12.4 should drive negative)", O.left, O.phase);

    /* 3. Falls past the wedge by 2 deg: FELL, motors off, 15 s window, same side, next amplitude */
    P = -14.5;
    tick1(0, 0, 0);
    CHECK(W.state == WS_RESET_WAIT, "no reset window after a fall (state %d)", W.state);
    CHECK(closes == 1 && results_seen == 1, "close/new_result %d/%d", closes, results_seen);
    CHECK(W.nres == 1 && W.res[0].outcome == WR_FELL && W.res[0].side == SIDE_BACK && fabs(W.res[0].amp - 0.50) < 1e-9, "result 1 wrong");
    CHECK(O.left == 0.0 && O.right == 0.0, "motors not off after a fall");
    P = -12.4;
    run(14000);
    CHECK(W.state == WS_RESET_WAIT, "window ended early");
    CHECK(O.countdown_ms > 0 && O.countdown_ms <= 1100, "countdown_ms %ld", O.countdown_ms);
    run(1100);
    CHECK(W.state == WS_READY || W.state == WS_COUNTDOWN, "window did not lead to READY (state %d)", W.state);
    reset_counters();
    run(1200 + 2100);
    CHECK(opens == 1 && fabs(first_burst_duty + 0.55) < 1e-9, "second burst %g, wanted -0.55", first_burst_duty);

    /* The wedge threshold is 2.0 deg BEFORE the wedge: -10.3 is outside -12.4 + 2.0 and still balancing, -10.5 is inside it */
    run(300);
    P = -10.3;
    run(20);
    CHECK(W.state == WS_BALANCE, "fell at -10.3 (limit is -10.4) state %d", W.state);
    P = -10.5;
    tick1(0, 0, 0);
    CHECK(W.state == WS_RESET_WAIT && W.res[1].outcome == WR_FELL, "no fall at -14.45");

    /* 4. Amplitudes: 0.50, 0.55 ... 0.75, then the side is exhausted and the test ends */
    fresh(SIDES_BACK);
    double seen[16]; int ns = 0;
    start();
    for (int guard = 0; guard < 40 && W.state != WS_DONE; guard++) {
        P = -12.4;
        reset_counters();
        long lim = 40000;
        while (!(O.phase == 0) && W.state != WS_DONE && lim-- > 0) tick1(0, 0, 0);
        if (W.state == WS_DONE) break;
        if (ns < 16) seen[ns++] = fabs(O.burst_duty);
        run(300);
        P = -14.6;                               /* fall */
        tick1(0, 0, 0);
    }
    CHECK(W.state == WS_DONE, "test did not end after the last amplitude");
    CHECK(ns == 6, "number of bursts %d, wanted 6 (0.50 .. 0.75)", ns);
    for (int i = 0; i < ns && i < 6; i++) CHECK(fabs(seen[i] - (0.50 + 0.05 * i)) < 1e-9, "burst %d was %g", i, seen[i]);
    CHECK(W.nres == 6, "results %d", W.nres);
    CHECK(strstr(W.msg, "no burst up to") != NULL, "final message: %s", W.msg);

    /* 5. Stable: pitch near 0, speed small for 3 s -> STABLE logged, hold, then done (back only) */
    fresh(SIDES_BACK);
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    P = 0.5; V = 100;
    run(400);                                    /* burst over, balancing */
    CHECK(W.state == WS_BALANCE, "state %d", W.state);
    run(3000);
    CHECK(W.state == WS_HOLD, "not STABLE after 3 s calm (state %d)", W.state);
    CHECK(W.nres == 1 && W.res[0].outcome == WR_STABLE, "no STABLE result");
    CHECK(O.phase == 2 && wedge_active(&W), "hold phase");
    reset_counters();
    run(9000);
    CHECK(W.state == WS_HOLD, "hold ended early");
    run(1500);
    CHECK(W.state == WS_DONE, "not done after the hold (state %d)", W.state);
    CHECK(closes == 1 && results_seen == 1 && O.left == 0.0, "close at hold end: closes %d results %d", closes, results_seen);
    CHECK(W.res[0].held_s >= 9.9 && W.res[0].held_s <= 10.2, "held_s %g", W.res[0].held_s);

    /* 6. Both sides: back stable, then forward (positive burst) */
    fresh(SIDES_BOTH);
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    P = 0.0; V = 0;
    run(400 + 3000 + 10100);
    CHECK(W.state == WS_RESET_WAIT && wedge_cur_side(&W) == SIDE_FWD, "did not go on to the forward wedge (state %d)", W.state);
    reset_counters();
    P = 12.0;
    run(15000 + 1100 + 2100);
    CHECK(opens == 1 && fabs(first_burst_duty - 0.50) < 1e-9, "forward burst %g, wanted +0.50", first_burst_duty);

    /* 7. Moved off the wedge during the countdown: no burst */
    fresh(SIDES_BACK);
    start();
    P = -12.4;
    until_state(WS_COUNTDOWN, 3000);
    P = -5.0;
    run(100);
    CHECK(W.state == WS_READY && opens == 0, "burst or no READY after the robot was picked up (state %d)", W.state);

    /* 8. Resting back on the wedge after the burst */
    fresh(SIDES_BACK);
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    run(160);
    P = -12.4;                                   /* lifted, handed over, then fell back onto the wedge */
    run(800);
    CHECK(W.res[0].outcome == WR_FELL && W.state == WS_RESET_WAIT, "back on the wedge: the wedge threshold ends it as FELL at once (state %d)", W.state);

    /* 9. Timeout: neither calm nor on the wedge */
    fresh(SIDES_BACK);
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    P = -6.0; R = 40.0;
    run(150 + 14800);
    CHECK(W.state == WS_BALANCE, "ended before the time limit (state %d)", W.state);
    run(400);
    CHECK(W.state == WS_RESET_WAIT && W.res[0].outcome == WR_TIMEOUT, "timeout not recorded (state %d)", W.state);
    R = 0.0;

    /* 10. Stop during the burst */
    fresh(SIDES_BACK);
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    run(50);
    tick1(0, 1, 0);
    CHECK(W.state == WS_DONE && O.left == 0.0 && O.right == 0.0, "Stop did not end the test with motors off");
    CHECK(W.res[0].outcome == WR_ABORT && closes == 1, "abort not recorded");

    /* 11. IMU failure while balancing */
    fresh(SIDES_BACK);
    start();
    P = -12.4;
    until_state(WS_BALANCE, 6000);
    tick1(0, 0, 1);
    CHECK(W.state == WS_DONE && W.res[0].outcome == WR_IMU && O.left == 0.0, "IMU failure not handled");

    /* 12. Burst never above 0.75 even if max_amp is set higher, and respects a lower max */
    fresh(SIDES_BACK);
    W.max_amp = 0.9;
    CHECK(fabs(W.start_amp + 5 * W.step_amp - 0.75) < 1e-9, "amplitude arithmetic");
    W.max_amp = 0.55;
    start();
    ns = 0;
    for (int guard = 0; guard < 10 && W.state != WS_DONE; guard++) {
        P = -12.4;
        long lim = 40000;
        while (!(O.phase == 0) && W.state != WS_DONE && lim-- > 0) tick1(0, 0, 0);
        if (W.state == WS_DONE) break;
        ns++;
        run(300); P = -14.6; tick1(0, 0, 0);
    }
    CHECK(ns == 2, "max_amp 0.55 gave %d bursts", ns);

    wedge_results_text(&W, buf, sizeof buf);
    CHECK(strstr(buf, "FELL") != NULL, "results text");

    /* 13. Early handover: the burst ends as soon as the pitch has risen lift_deg off the wedge (back), or fallen (forward) */
    fresh(SIDES_BACK);
    W.lift_deg = 3.0; W.burst_ms = 150; lift_at = 0;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    run(40);
    CHECK(W.state == WS_BURST, "left the burst before it lifted");
    P = -9.0;                                    /* lifted 3.4 deg */
    run(2);
    CHECK(W.state == WS_BALANCE, "no hand over after lifting (state %d)", W.state);
    CHECK(W.burst_used_ms >= 40 && W.burst_used_ms < 60, "burst ran %ld ms", W.burst_used_ms);
    CHECK(O.phase == 1 && O.burst_duty == 0.0, "still bursting after the hand over");
    fresh(SIDES_FWD);
    W.lift_deg = 3.0; lift_at = 0;
    start();
    P = 12.0;
    until_state(WS_BURST, 6000);
    run(10);
    P = 8.9;
    run(2);
    CHECK(W.state == WS_BALANCE, "forward side: no hand over after lifting");
    wedge_t d;
    wedge_init(&d);
    CHECK(fabs(d.start_amp - 0.25) < 1e-9, "default first burst %g", d.start_amp);


    /* 14. No lift: the burst time runs out without the pitch moving off the wedge -> NO_LIFT at once, motors off */
    fresh(SIDES_BACK);
    W.burst_ms = 150; lift_at = 0;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    run(120);
    CHECK(W.state == WS_BURST, "gave up before burst_ms");
    run(60);
    CHECK(W.state == WS_RESET_WAIT, "no stop after a burst that did not lift (state %d)", W.state);
    CHECK(W.nres == 1 && W.res[0].outcome == WR_NOLIFT && closes == 1, "NO_LIFT not recorded");
    CHECK(O.left == 0.0 && O.right == 0.0 && O.phase == -1, "motors not off after NO_LIFT: %g %g", O.left, O.right);
    CHECK(W.res[0].burst_used_ms >= 145 && W.res[0].burst_used_ms <= 155, "burst_used_ms %d", W.res[0].burst_used_ms);
    fresh(SIDES_FWD);
    W.burst_ms = 150; lift_at = 0;
    start();
    P = 12.0;
    until_state(WS_BURST, 6000);
    run(160);
    CHECK(W.state == WS_RESET_WAIT && W.res[0].outcome == WR_NOLIFT && O.left == 0.0, "forward side NO_LIFT");

    /* 15. Scaled burst: duty = kb x degrees off the balance angle, kb swept, never above 0.75 */
    fresh(SIDES_BACK);
    W.prop_mode = 1; W.burst_ms = 150; lift_at = 0; W.lift_deg = 10.0;
    W.kr = 0.0; W.kw = 0.0;
    W.kb_start = 0.030; W.kb_step = 0.005;
    start();
    double kbs[3] = { 0.030, 0.035, 0.040 };
    for (int i = 0; i < 3; i++) {
        P = -12.4;
        long lim = 60000;
        while (!(O.phase == 0) && W.state != WS_DONE && lim-- > 0) tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty + kbs[i] * 12.4) < 1e-9, "scaled burst %d: duty %g, wanted %g", i, O.burst_duty, -kbs[i] * 12.4);
        P = -8.0;                                /* 4.4 deg up, under lift_deg 10: still bursting, now smaller */
        tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty + kbs[i] * 8.0) < 1e-9, "burst did not shrink with the angle: %g", O.burst_duty);
        P = -12.4;
        run(200);
        CHECK(W.state == WS_RESET_WAIT && W.res[i].outcome == WR_NOLIFT, "scaled attempt %d: state %d", i, W.state);
        CHECK(W.res[i].prop == 1 && fabs(W.res[i].amp - kbs[i]) < 1e-9 && W.res[i].peak_duty > 0.0, "result %d swept value", i);
    }
    fresh(SIDES_BACK);
    W.prop_mode = 1; W.burst_ms = 150; lift_at = 0; W.kr = W.kw = 0.0;
    W.kb_start = 0.080;                          /* 0.080 x 12.4 = 0.99 -> capped at 0.75 */
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    CHECK(fabs(O.burst_duty + 0.75) < 1e-9, "cap: duty %g", O.burst_duty);
    fresh(SIDES_FWD);
    W.prop_mode = 1; W.burst_ms = 150; lift_at = 0; W.kr = W.kw = 0.0;
    W.kb_start = 0.030;
    start();
    P = 12.0;
    until_state(WS_BURST, 6000);
    CHECK(fabs(O.burst_duty - 0.030 * 12.0) < 1e-9, "forward scaled burst %g", O.burst_duty);

    /* 16. Velocity terms: faster fall toward the wedge and faster wheels already running add duty; the wrong way adds none */
    for (int side = 0; side < 2; side++) {
        double sg = side ? 1.0 : -1.0;
        fresh(side ? SIDES_FWD : SIDES_BACK);
        W.prop_mode = 1; W.burst_ms = 400; lift_at = 0; W.lift_deg = 10.0;
        W.kb_start = 0.030; W.kr = 0.002; W.kw = 0.00008;
        start();
        P = side ? 12.0 : -12.4;
        until_state(WS_BURST, 6000);
        double ang = 0.030 * (side ? 12.0 : 12.4);
        R = 0.0; V = 0.0;
        tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty - sg * ang) < 1e-9, "side %d: no velocity, duty %g", side, O.burst_duty);
        R = sg * 100.0; V = 0.0;                 /* falling toward the wedge at 100 deg/s */
        tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty - sg * (ang + 0.2)) < 1e-9, "side %d: fall rate term, duty %g", side, O.burst_duty);
        R = 0.0; V = sg * 1000.0;                /* wheels already running the burst way */
        tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty - sg * (ang + 0.08)) < 1e-9, "side %d: wheel speed term, duty %g", side, O.burst_duty);
        R = -sg * 100.0; V = -sg * 1000.0;       /* rising and rolling the other way: nothing extra */
        tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty - sg * ang) < 1e-9, "side %d: wrong-way velocity added duty, %g", side, O.burst_duty);
        R = sg * 300.0; V = sg * 3000.0;
        tick1(0, 0, 0);
        CHECK(fabs(O.burst_duty - sg * 0.75) < 1e-9, "side %d: cap with velocity terms, duty %g", side, O.burst_duty);
        R = 0.0; V = 0.0;
    }
    fresh(SIDES_BACK);                           /* fixed mode ignores kr and kw */
    W.kr = 0.002; W.kw = 0.00008;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    R = -300.0; V = -3000.0;
    tick1(0, 0, 0);
    CHECK(fabs(O.burst_duty + 0.50) < 1e-9, "fixed burst changed with velocity: %g", O.burst_duty);
    R = 0.0; V = 0.0;

    /* 17. Moving the other way after the pickup: stopped after rev_ms, but only if it lasts */
    for (int side = 0; side < 2; side++) {
        double sg = side ? 1.0 : -1.0;               /* the burst direction */
        fresh(side ? SIDES_FWD : SIDES_BACK);
        lift_at = 0;
        start();
        P = side ? 12.0 : -12.4;
        until_state(WS_BURST, 6000);
        P = side ? 8.0 : -8.0;                       /* lifted 4 deg */
        V = sg * 1500.0;                             /* running the burst way: never a reason to stop */
        run(2000);
        CHECK(W.state == WS_BALANCE, "side %d: stopped for moving the same way (state %d)", side, W.state);
        V = -sg * 800.0;                             /* the other way ... */
        run(600);
        V = -sg * 100.0;                             /* ... but only for 600 ms, then slow: no stop */
        run(600);
        V = -sg * 800.0;
        run(900);
        CHECK(W.state == WS_BALANCE, "side %d: stopped before rev_ms (state %d)", side, W.state);
        run(200);
        CHECK(W.state == WS_RESET_WAIT && W.res[0].outcome == WR_OTHERWAY, "side %d: no OTHER_WAY stop (state %d)", side, W.state);
        CHECK(O.left == 0.0 && O.right == 0.0 && closes == 1, "side %d: motors not off after OTHER_WAY", side);
        CHECK(W.res[0].peak_rev >= 799.0 && W.res[0].peak_run >= 1499.0, "side %d: peaks %g %g", side, W.res[0].peak_rev, W.res[0].peak_run);
        V = 0.0;
    }
    fresh(SIDES_BACK);                               /* 400 edges/s the other way is under rev_speed 500: ignored */
    lift_at = 0;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    P = -8.0; V = 400.0;
    run(3000);
    CHECK(W.state == WS_BALANCE, "stopped for a slow drift the other way (state %d)", W.state);
    V = 0.0;

    /* 18. Sit-up test: no wedge angles, no burst; hold upright, let go, the PID takes over */
    fresh(SIDES_FREE);
    W.wedge_back = NAN; W.wedge_fwd = NAN;
    start();
    CHECK(W.state == WS_READY, "sit-up test did not start without wedge angles (state %d)", W.state);
    P = 5.0;
    run(1500);
    CHECK(W.state == WS_READY, "sit-up test left READY while tilted");
    P = 0.3; V = 50;
    run(1100);
    CHECK(W.state == WS_COUNTDOWN && !wedge_active(&W), "no countdown once upright (state %d)", W.state);
    run(2100);
    CHECK(W.state == WS_BALANCE && burst_passes == 0 && opens == 1, "sit-up: state %d burst passes %d opens %d", W.state, burst_passes, opens);
    CHECK(O.phase == 1, "sit-up: balance phase");
    run(3100);
    CHECK(W.state == WS_HOLD && W.nres == 1 && W.res[0].outcome == WR_STABLE && W.res[0].side == SIDE_FREE, "sit-up not logged STABLE (state %d)", W.state);
    run(10100);
    CHECK(W.state == WS_DONE && closes == 1, "sit-up did not finish after the hold (state %d)", W.state);
    wedge_results_text(&W, buf, sizeof buf);
    CHECK(strstr(buf, "sit-up") != NULL && strstr(buf, "STABLE") != NULL, "results text: %s", buf);
    fresh(SIDES_FREE);                               /* falls: one attempt, then done, no next burst */
    W.wedge_back = NAN; W.wedge_fwd = NAN;
    start();
    P = 0.0;
    until_state(WS_BALANCE, 6000);
    run(100);
    P = 11.0;                                        /* past FREE_FALL_DEG */
    run(5);
    CHECK(W.state == WS_DONE && W.nres == 1 && W.res[0].outcome == WR_FELL && O.left == 0.0, "sit-up fall: state %d", W.state);
    fresh(SIDES_FREE);                               /* stop in the countdown */
    start();
    P = 0.0;
    until_state(WS_COUNTDOWN, 6000);
    tick1(0, 1, 0);
    CHECK(W.state == WS_DONE && O.left == 0.0, "stop during the sit-up countdown");

    /* 19. Feed forwards add their share only when switched on; the pickup numbers are recorded */
    double l0 = 0, l1 = 0, l2 = 0, l3 = 0, l4 = 0;
    for (int k = 0; k < 5; k++) {
        fresh(SIDES_BACK);
        lift_at = 0;
        W.kf_emf = (k == 1) ? 0.5 : 0.0;
        W.kc = (k == 2 || k == 3) ? 0.002 : 0.0;
        start();
        P = -12.4;
        until_state(WS_BURST, 6000);
        P = -8.0; R = 120.0; V = -1800.0;
        tick1(0, 0, 0);                              /* hand over pass */
        CHECK(W.state == WS_BALANCE && fabs(W.ho_rate - 120.0) < 1e-9 && fabs(W.ho_speed - 1800.0) < 1e-9, "hand over numbers %g %g", W.ho_rate, W.ho_speed);
        P = -6.0; R = (k >= 3) ? -100.0 : 100.0; V = -1800.0;
        run(4);
        double l = O.left;
        if (k == 0) l0 = l; else if (k == 1) l1 = l; else if (k == 2) l2 = l; else if (k == 3) l3 = l; else l4 = l;
        if (k == 0) {
            P = 3.0; run(5);                         /* swings 3 deg past balance */
            CHECK(fabs(W.overshoot - 3.0) < 1e-9, "overshoot %g", W.overshoot);
            P = -14.6; R = 0.0; V = 0.0; tick1(0, 0, 0);
            CHECK(W.res[0].outcome == WR_FELL && fabs(W.res[0].overshoot - 3.0) < 1e-9 && fabs(W.res[0].ho_rate - 120.0) < 1e-9, "result keeps the pickup numbers");
        }
        R = 0.0; V = 0.0;
    }
    CHECK(fabs((l1 - l0) - 0.5 * -1800.0 / 6073.0) < 1e-6, "back-EMF feed forward added %g, wanted %g", l1 - l0, 0.5 * -1800.0 / 6073.0);
    CHECK(l2 - l0 > 0.15 && l2 - l0 < 0.21, "catch brake added %g (wanted about +0.19, against the rotation)", l2 - l0);
    CHECK(fabs(l3 - l4) < 1e-12, "catch brake fired on a rate away from balance: %g vs %g", l3, l4);

    /* 20. AUTO test: bursts off whichever wedge it rests on, no reset window, retunes after every attempt, then drives both ways */
    fresh(SIDES_AUTO);
    start();
    CHECK(W.state == WS_READY && W.autom, "auto test did not start (state %d)", W.state);
    CHECK(to_burst(12.0), "no burst from the forward wedge");
    CHECK(wedge_cur_side(&W) == SIDE_FWD && O.burst_duty > 0.0, "forward wedge burst: side %d duty %g", wedge_cur_side(&W), O.burst_duty);
    CHECK(fabs(W.kb_cur - W.kb_start) < 1e-12 && W.kc == 0.0 && W.kf_emf == 0.0, "first attempt is the baseline");
    run(300);
    P = -14.5;                                       /* fell all the way over onto the BACK wedge */
    tick1(0, 0, 0);
    CHECK(W.state == WS_READY && W.nres == 1 && W.res[0].outcome == WR_FELL && W.res[0].side == SIDE_FWD, "no instant READY after the fall (state %d)", W.state);
    CHECK(to_burst(-12.4), "no burst from the back wedge");
    CHECK(wedge_cur_side(&W) == SIDE_BACK && O.burst_duty < 0.0, "it did not burst off the wedge it rests on: side %d duty %g", wedge_cur_side(&W), O.burst_duty);
    run(300); P = 14.5; tick1(0, 0, 0);
    CHECK(to_burst(12.0), "third burst");
    CHECK(W.kc > 0.0 && W.kc <= 0.0011 && W.kf_emf == 0.0, "third attempt should keep trying small catch brake steps: kc %g kf %g", W.kc, W.kf_emf);
    run(300); P = -14.5; tick1(0, 0, 0);
    CHECK(to_burst(-12.4), "fourth burst");
    CHECK(W.kf_emf == 0.0 && W.kc >= 0.0 && W.kc <= 0.010, "the back-EMF share must stay where it was set: kf %g kc %g", W.kf_emf, W.kc);
    CHECK(W.res[1].kc_used > 0.0009 && W.res[1].kc_used < 0.0011 && W.res[3].kf_used == 0.0, "results keep what each attempt used");
    run(300); P = 14.5; tick1(0, 0, 0);
    /* now a stable pickup, then it drives forward */
    CHECK(to_burst(12.0), "fifth burst");
    run(160);
    P = 0.3; V = 50.0;
    run(3200);
    CHECK(W.state == WS_HOLD && W.res[4].outcome == WR_STABLE, "auto: not stable (state %d)", W.state);
    reset_counters();
    run(2100);
    CHECK(W.state == WS_DRIVE && W.drive_dir == 1 && opens == 1 && closes == 1, "auto: no drive after standing still (state %d opens %d closes %d)", W.state, opens, closes);
    run(300);
    CHECK(O.phase == 3 && W.c.speed_cmd > 0.0, "driving forward: phase %d speed command %g", O.phase, W.c.speed_cmd);
    double kv_seed = W.kv_seed;
    double kv_before = W.kv_att0;               /* the Kv this drive started with */
    CHECK(fabs(kv_before - kv_seed) < 1e-12, "Kv moved before the drive (calm standing): %g vs %g", kv_before, kv_seed);
    V = 1800.0; run(5);
    P = 9.9;                                         /* 2.1 deg short of the forward wedge: not there yet */
    tick1(0, 0, 0);
    CHECK(W.state == WS_DRIVE, "drive ended 2.1 deg before the wedge (state %d)", W.state);
    P = 10.1;                                        /* within the 2.0 deg wedge threshold: it hit it */
    tick1(0, 0, 0);
    CHECK(W.state == WS_READY && W.res[5].outcome == WR_DRIVE && W.res[5].side == SIDE_FWD, "drive hit not recorded (state %d)", W.state);
    CHECK(O.left == 0.0 && O.right == 0.0 && W.res[5].peak_drive >= 1799.0 && fabs(W.res[5].kv0 - kv_before) < 1e-12, "drive result: peak %g kv0 %g", W.res[5].peak_drive, W.res[5].kv0);
    CHECK(W.drives_done == 1 && W.drive_dir == -1, "drive bookkeeping");
    V = 0.0;
    /* it lies on the forward wedge, bursts again, stands still, drives BACK */
    CHECK(to_burst(12.0), "burst after the drive");
    run(160);
    P = 0.3;
    run(3200 + 2100);
    CHECK(W.state == WS_DRIVE && W.drive_dir == -1, "second drive did not start (state %d)", W.state);
    run(300);
    CHECK(W.c.speed_cmd < 0.0, "backward drive: speed command %g", W.c.speed_cmd);
    P = -11.5;
    tick1(0, 0, 0);
    CHECK(W.state == WS_DONE && W.res[W.nres - 1].outcome == WR_DRIVE && W.res[W.nres - 1].side == SIDE_BACK && strstr(W.msg, "finished") != NULL, "auto test did not end after both drives: %s", W.msg);
    CHECK(O.left == 0.0, "motors on after the last drive");

    /* a failing pickup never gives a drive; the attempt limit ends the test */
    fresh(SIDES_AUTO);
    W.auto_max = 3;
    start();
    for (int i = 0; i < 3; i++) {
        CHECK(to_burst(i % 2 ? -12.4 : 12.0), "limit test burst %d", i);
        run(300); P = i % 2 ? 14.5 : -14.5; tick1(0, 0, 0);
    }
    CHECK(W.state == WS_DONE && W.nres == 3 && strstr(W.msg, "did not reach") != NULL, "attempt limit: state %d msg %s", W.state, W.msg);

    /* no lift: the burst grows, the feed forwards are not touched */
    fresh(SIDES_AUTO);
    W.burst_ms = 150; lift_at = 0;
    start();
    CHECK(to_burst(-12.4), "no-lift burst 1");
    double kb0 = W.kb_cur;
    run(200);
    CHECK(W.state == WS_READY && W.res[0].outcome == WR_NOLIFT, "auto NO_LIFT (state %d)", W.state);
    CHECK(fabs(W.kb_cur - (kb0 + W.kb_step)) < 1e-12 && W.hc_kc.have == 0, "NO_LIFT should raise the burst only: kb %g", W.kb_cur);
    CHECK(to_burst(-12.4) && fabs(W.res[0].kb_used - kb0) < 1e-12, "second burst after NO_LIFT");
    CHECK(fabs(W.amp - W.kb_cur) < 1e-12 && W.amp > kb0, "second burst did not use the larger kb");

    /* 21. Speed feedback Kv adapted while it runs (auto test only), and carried from one attempt to the next */
    fresh(SIDES_AUTO);
    lift_at = 0;
    start();
    CHECK(to_burst(-12.4), "kv test burst");
    double kvs = W.kv_seed;
    CHECK(kvs > 0.0 && fabs(W.c.kv - kvs) < 1e-12, "Kv seed %g now %g", kvs, W.c.kv);
    P = -8.0; V = 0.0;
    run(400);                                        /* hand over, past the 200 ms catch window, calm */
    CHECK(fabs(W.c.kv - kvs) < 1e-12, "Kv changed while calm: %g", W.c.kv);
    P = W.c.theta0; V = -2000.0; R = 0.0;            /* rolling away slowly, standing near balance, long enough to count */
    run(1500);
    double kv_up = W.c.kv;
    CHECK(kv_up > kvs * 1.1, "Kv did not rise during a slow roll-away: %g vs %g", kv_up, kvs);
    run(30000 / 3);
    CHECK(W.state == WS_RESET_WAIT || W.state == WS_READY || W.c.kv <= 2.5 * kvs + 1e-12, "Kv above its limit %g", W.c.kv);
    V = 0.0; R = 150.0;                              /* pitch hunting fast */
    double kv_hi = W.c.kv;
    run(1);
    if (W.state == WS_BALANCE) { run(1500); CHECK(W.c.kv < kv_hi, "Kv did not fall while hunting: %g vs %g", W.c.kv, kv_hi); }
    R = 0.0;
    fresh(SIDES_AUTO);                               /* the Kv an attempt ends with is the next one's start */
    lift_at = 0;
    W.burst_ms = 150;
    start();
    P = -12.4;
    CHECK(to_burst(-12.4), "carry test burst");
    P = W.c.theta0; V = -2000.0;
    run(1800);
    double kv_end = W.c.kv;
    P = 14.6; V = 0.0; tick1(0, 0, 0);               /* fell */
    CHECK(W.state == WS_READY && kv_end > W.kv_seed, "carry test setup (state %d, kv %g)", W.state, kv_end);
    CHECK(to_burst(12.0), "second burst");
    CHECK(fabs(W.kv_att0 - kv_end) < 1e-12 && fabs(W.c.kv - kv_end) < 1e-12, "Kv was not carried to the next attempt: %g vs %g", W.c.kv, kv_end);
    run(200);
    CHECK(fabs(W.res[0].kv1 - kv_end) < 1e-12, "result did not record the final Kv");
    /* 21b. Kv must NOT rise for a speed oscillation (the error flips sign every 160 ms) or for a robot pinned on a wedge (12/05 16:08 run) */
    fresh(SIDES_AUTO);
    lift_at = 0;
    start();
    CHECK(to_burst(-12.4), "kv ratchet test burst");
    double kv0r = W.c.kv;
    P = W.c.theta0; V = 0.0; R = 0.0;
    run(400);
    for (int i = 0; i < 8 && W.state == WS_BALANCE; i++) { V = 1500.0; run(160); V = -1500.0; run(160); }
    CHECK(W.c.kv <= kv0r + 1e-12, "Kv rose during a speed oscillation: %g vs %g", W.c.kv, kv0r);
    P = -8.0; V = -2000.0; R = 0.0;
    run(1200);
    CHECK(W.c.kv <= kv0r + 1e-12, "Kv rose while pinned away from balance: %g vs %g", W.c.kv, kv0r);
    V = 0.0; R = 0.0;
    fresh(SIDES_BACK);                               /* the other tests: Kv never touched */
    lift_at = 0;
    W.kv_adapt = 0.0005;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    double kv_fixed = W.c.kv;
    P = -8.0; V = -2000.0;
    run(1500);
    CHECK(fabs(W.c.kv - kv_fixed) < 1e-12, "Kv adapted outside the auto test");
    V = 0.0;

    /* 22. ROCK autotune: stand still, then rock back and forth, score every cycle, rock harder while the cycles are good */
    fresh(SIDES_ROCK);
    start();
    CHECK(W.state == WS_READY && W.autom && W.rock, "rock autotune did not start (state %d)", W.state);
    CHECK(to_burst(12.0), "rock: no burst");
    run(160);
    P = 0.3; V = 50.0;
    run(3200);
    CHECK(W.state == WS_HOLD, "rock: not stable (state %d)", W.state);
    reset_counters();
    run(2100);
    CHECK(W.state == WS_DRIVE && W.rock && opens == 1 && strcmp(W.tag, "rock") == 0, "rock phase did not start (state %d tag %s)", W.state, W.tag);
    follow_cmd = 1;
    run(1000);
    CHECK(O.phase == 3 && W.c.speed_cmd > 300.0 && W.c.speed_cmd <= 400.0 + 1e-9, "first half goes forward at the first rocking speed: cmd %g", W.c.speed_cmd);
    run(1000);
    CHECK(W.c.speed_cmd < -300.0, "second half goes back: cmd %g", W.c.speed_cmd);
    double amp_seen[12]; int nseen = 0; amp_seen[nseen++] = W.rock_amp;
    long lim = 400000;
    int last_cycles = W.rock_cycles;
    while (W.state == WS_DRIVE && lim-- > 0) {
        tick1(0, 0, 0);
        if (W.rock_cycles != last_cycles && nseen < 12) { amp_seen[nseen++] = W.rock_amp; last_cycles = W.rock_cycles; }
        CHECK(W.c.kv_range >= 2.0 - 1e-9 && W.c.kv_range <= 6.0 + 1e-9 && W.kcmd >= 0.0 && W.kcmd <= 0.00016 + 1e-12, "tuned values left their limits: %g %g", W.c.kv_range, W.kcmd);
    }
    follow_cmd = 0;
    CHECK(W.state == WS_DONE && strstr(W.msg, "finished") != NULL && strstr(W.msg, "Best found") != NULL, "rock autotune did not finish: state %d msg %s", W.state, W.msg);
    CHECK(W.rock_cycles == 9 && W.rock_report == 1, "cycles %d", W.rock_cycles);
    CHECK(nseen >= 3 && amp_seen[1] > amp_seen[0] * 1.29 && amp_seen[2] > amp_seen[1] * 1.29, "rocking speed did not grow after good cycles");
    CHECK(fabs(W.rock_amp - 2000.0) < 1e-9, "did not reach full speed: %g", W.rock_amp);
    CHECK(O.left == 0.0 && closes == 2 && W.nres == 1 + 9, "end (the stable pickup log and the rock log both closed): motors %g closes %d results %d", O.left, closes, W.nres);
    CHECK(W.res[1].rock && W.res[1].outcome == WR_ROCK && W.res[1].amp > 399.0 && W.res[1].cost >= 0.0 && W.res[1].cost < 2.0, "cycle row: rock %d amp %g cost %g", W.res[1].rock, W.res[1].amp, W.res[1].cost);
    CHECK(W.hc_range.have && W.hc_cmd.have, "cycles were not used to tune");
    wedge_results_text(&W, buf, sizeof buf);
    CHECK(strstr(buf, "rock") != NULL && strstr(buf, "cycle") != NULL, "results text: %s", buf);

    /* it falls while rocking: scored badly, no drive counted, back to the wedges, rocks more gently afterwards */
    fresh(SIDES_ROCK);
    start();
    to_burst(12.0);
    run(160);
    P = 0.3; V = 0.0;
    run(3200 + 2100);
    follow_cmd = 1;
    run(3000 * 3 + 100);                              /* three good cycles */
    CHECK(W.state == WS_DRIVE && W.rock_cycles == 3, "rock setup: state %d cycles %d", W.state, W.rock_cycles);
    double amp_before = W.rock_amp;
    follow_cmd = 0;
    P = -14.6;
    tick1(0, 0, 0);
    CHECK(W.state == WS_READY && W.res[W.nres - 1].outcome == WR_FELL && W.res[W.nres - 1].rock && W.res[W.nres - 1].cost >= 10.0,
          "fall while rocking: state %d", W.state);
    CHECK(W.rock_amp < amp_before * 0.7 && W.rock_amp >= 0.5 * W.rock_amp0, "rocking speed not reduced after the fall: %g from %g", W.rock_amp, amp_before);
    CHECK(W.drives_done == 0 && W.in_drive == 0 && O.left == 0.0, "a fall must not count as a drive");
    CHECK(to_burst(-12.4), "burst after the rock fall");
    run(160);
    P = 0.3;
    run(3200 + 2100);
    CHECK(W.state == WS_DRIVE && W.rock && W.rock_cycles == 3, "rocking did not resume (state %d cycles %d)", W.state, W.rock_cycles);


    /* 22b. Runaway guard: wheels driving one way for run_ms without being told to: the duty fades out, then the attempt ends */
    fresh(SIDES_BACK);
    W.run_ms = 1500; W.fade_ms = 1000; W.run_speed = 300.0;
    lift_at = 0;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    P = -5.0; V = -1500.0; R = 0.0;                  /* lifted, then rolling away and not coming back */
    run(500);
    CHECK(W.state == WS_BALANCE, "runaway: stopped after 0.5 s (state %d)", W.state);
    run(900);
    CHECK(W.state == WS_BALANCE, "runaway: stopped before 1.5 s (state %d)", W.state);
    double full = fabs(O.left);
    run(500);                                        /* 1.9 s: half way through the fade */
    CHECK(W.state == WS_BALANCE && fabs(O.left) < full * 0.8 && O.left != 0.0, "runaway: no gradual fade (left %g, full %g)", O.left, full);
    run(700);
    CHECK(W.state == WS_RESET_WAIT && W.res[0].outcome == WR_RUNAWAY && O.left == 0.0 && closes == 1,
          "runaway: not ended after the fade (state %d)", W.state);
    V = 0.0;
    fresh(SIDES_BACK);                               /* it keeps changing direction: never trips */
    W.run_ms = 1500; W.fade_ms = 1000;
    lift_at = 0;
    start();
    P = -12.4;
    until_state(WS_BURST, 6000);
    P = -5.0;
    for (int i = 0; i < 5; i++) { V = 1000.0; run(1000); V = -1000.0; run(1000); }
    CHECK(W.state == WS_BALANCE, "runaway: tripped although the direction kept changing (state %d)", W.state);
    V = 0.0;

    /* 22d. Auto test: a failed pickup that did not get the angle far enough is followed by a harder burst, by more the shorter it fell */
    fresh(SIDES_AUTO);
    W.reach_past = 2.0; W.kb_step = 0.005; W.kb_max = 0.09;
    lift_at = 0;
    start();
    CHECK(to_burst(-12.4), "reach test burst");
    double kb_a = W.kb_cur;
    P = -8.0; R = 0.0;                               /* lifted 4.4 deg: balance (theta0) is still far off */
    run(60);
    P = -12.0;                                       /* and it fell back */
    run(40);
    CHECK(W.state == WS_READY && W.res[W.nres - 1].outcome == WR_FELL, "reach test: no FELL (state %d)", W.state);
    CHECK(W.res[W.nres - 1].reach < -5.0, "reach recorded %g", W.res[W.nres - 1].reach);
    CHECK(fabs(W.kb_cur - (kb_a + 3.0 * 0.005)) < 1e-9, "far short: burst not raised by 3 steps (%g -> %g)", kb_a, W.kb_cur);
    double kb_b = W.kb_cur;
    CHECK(to_burst(-12.4), "reach test burst 2");
    P = W.c.theta0 + 1.0; run(60);                   /* 1 deg past balance: 1 deg short of the 2 deg wanted */
    P = -12.0; run(40);
    CHECK(W.state == WS_READY && fabs(W.kb_cur - (kb_b + 2.0 * 0.005)) < 1e-9, "1 deg short: burst not raised by 2 steps (%g -> %g)", kb_b, W.kb_cur);
    double kb_c = W.kb_cur;
    CHECK(to_burst(-12.4), "reach test burst 3");
    P = W.c.theta0 + 2.5; run(60);                   /* got far enough, fell anyway: no stronger burst */
    P = -12.0; run(40);
    CHECK(W.state == WS_READY && fabs(W.kb_cur - kb_c) < 1e-12 && W.res[W.nres - 1].reach >= 2.0, "far enough but fell: burst changed (%g -> %g)", kb_c, W.kb_cur);

    /* 22c. A drive stops 2.0 deg before the wedge (the wedge threshold), not 1.0 */
    fresh(SIDES_AUTO);
    CHECK(W.fall_margin == 2.0, "default wedge threshold %g", W.fall_margin);

    printf("%d checks, %d failed\n", checks, fails);
    if (fails == 0) printf("ALL CHECKS PASSED\n");
    return fails ? 1 : 0;
}
