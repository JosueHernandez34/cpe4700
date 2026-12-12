/* Off-robot check of thr_ctrl.c (audit items 2, 4, 5, 6, 8, 9) with fake numbers. No hardware, no threads. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "thr_ctrl.h"

static int fails;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } else printf("ok:   %s\n", msg); } while (0)

static void armed_ctrl(ctrl_t *c, thr_x_t *x)
{
    ctrl_init(c);
    thr_x_init(x);
    c->kp = 0.1; c->ki = 0.0; c->kd = 0.0; c->kv = 0.0;
    c->armed = 1;
}

int main(void)
{
    /* ---- item 2: speed filter ---- */
    {
        thr_sfilt_t f;
        thr_sfilt_reset(&f);
        double v = 0.0, prev = -1.0;
        int changes = 0;
        double t;
        for (t = 0.0; t < 0.1; t += 0.001) v = thr_sfilt_update(&f, t, 0.0);
        CHECK(v == 0.0, "filter: a constant 0 stays 0");
        for (; t < 0.2; t += 0.001) {
            v = thr_sfilt_update(&f, t, 1000.0);
            if (v != prev) { changes++; prev = v; }
        }
        CHECK(fabs(v - 1000.0) < 1e-9, "filter: after a step it reaches the new value (50 ms window passed)");
        CHECK(changes <= 6 && changes >= 3, "filter: the output changes only every 20 ms (3 to 6 changes in 100 ms)");
        thr_sfilt_reset(&f);
        for (t = 0.0; t < 0.2; t += 0.001) v = thr_sfilt_update(&f, t, (t < 0.1) ? 0.0 : 1000.0);
        /* at t = 0.12 the 50 ms window holds only 1000s (from 0.07..0.12 -> 0.07..0.1 are 0): mean must be between */
        thr_sfilt_reset(&f);
        double mid = 0.0;
        for (t = 0.0; t < 0.125; t += 0.001) mid = thr_sfilt_update(&f, t, (t < 0.1) ? 0.0 : 1000.0);
        CHECK(mid > 0.0 && mid < 1000.0, "filter: during the step the average is between the two values (a real moving average)");
    }

    /* ---- item 5: pitch rate from IMU updates ---- */
    {
        thr_rate_t r;
        thr_rate_reset(&r);
        double rate = 0.0, pitch = 0.0, t;
        int tick = 0;
        for (t = 0.0; t < 1.0; t += 0.001, tick++) {          /* IMU updates every 10 ms, +0.1 deg each: 10 deg/s */
            if (tick % 10 == 0) pitch += 0.1;
            rate = thr_rate_update(&r, t, pitch);
        }
        CHECK(fabs(rate - 10.0) < 1.5, "rate: IMU updates 10 ms apart, +0.1 deg each, give about 10 deg/s");
        thr_rate_reset(&r);
        pitch = 0.0; tick = 0;
        for (t = 0.0; t < 1.0; t += 0.001, tick++) {          /* updates every 12 ms (measured time between them is used) */
            if (tick % 12 == 0) pitch += 0.12;
            rate = thr_rate_update(&r, t, pitch);
        }
        CHECK(fabs(rate - 10.0) < 1.5, "rate: updates 12 ms apart, +0.12 deg each: the measured time between updates is used, still 10 deg/s");
        for (; t < 1.5; t += 0.001) rate = thr_rate_update(&r, t, pitch);
        CHECK(fabs(rate) < 0.2, "rate: a value that stops changing decays to 0 (forced update after 15 ms)");
    }

    /* ---- item 4: measured dt ---- */
    {
        ctrl_t a, b; thr_x_t xa, xb; ctrl_in_t in; thr_out_t oa, ob;
        armed_ctrl(&a, &xa); armed_ctrl(&b, &xb);
        a.ki = b.ki = 0.005;
        in.pitch = a.theta0 - 1.0; in.pitch_rate = 0.0; in.speed = 0.0; in.steer = 0.0;
        for (int i = 0; i < 1000; i++) thr_ctrl_update(&a, &xa, &in, &oa, 0.001);
        for (int i = 0; i < 500; i++)  thr_ctrl_update(&b, &xb, &in, &ob, 0.002);
        CHECK(fabs(a.integral - b.integral) < 1e-9, "dt: 1000 passes of 1 ms and 500 passes of 2 ms (same 1 s) give the same integral");
        CHECK(fabs(a.integral - 1.0) < 1e-6 || a.ki * a.integral >= I_LIMIT - 1e-9, "dt: the integral is error times seconds (1 deg for 1 s = 1.0, or the anti-windup limit)");
        ctrl_t c; thr_x_t xc; thr_out_t oc;
        armed_ctrl(&c, &xc); c.ki = 0.005;
        thr_ctrl_update(&c, &xc, &in, &oc, 0.0);
        CHECK(isfinite(c.integral) && fabs(c.integral - 0.001 * 1.0) < 1e-9, "dt: a zero or bad time step falls back to 1 ms");
    }

    /* ---- items 6 and 9: deadband per direction, output after the deadband ---- */
    {
        ctrl_t c; thr_x_t x; ctrl_in_t in; thr_out_t o;
        armed_ctrl(&c, &x);
        x.db_pos = 0.06; x.db_neg = 0.03;
        in.pitch_rate = 0.0; in.speed = 0.0; in.steer = 0.0;
        in.pitch = c.theta0 + 1.0;          /* error -1: pid output = -(0.1 * -1) = +0.1 */
        thr_ctrl_update(&c, &x, &in, &o, 0.001);
        CHECK(fabs(o.o.pid_output - 0.1) < 1e-12 && fabs(o.after_db - 0.16) < 1e-12, "deadband: positive output gets the positive offset (0.1 -> 0.16)");
        in.pitch = c.theta0 - 1.0;
        thr_ctrl_update(&c, &x, &in, &o, 0.001);
        CHECK(fabs(o.o.pid_output + 0.1) < 1e-12 && fabs(o.after_db + 0.13) < 1e-12, "deadband: negative output gets the negative offset (-0.1 -> -0.13)");
        CHECK(fabs(o.o.left - o.after_db) < 1e-12 && fabs(o.o.right - o.after_db) < 1e-12, "debug output: after_db is what reaches both wheels (no steering, under the clamp)");
        /* both offsets at the old value: identical to the polling controller */
        ctrl_t p, q; thr_x_t xq; ctrl_in_t ii; ctrl_out_t op; thr_out_t oq;
        ctrl_init(&p); p.armed = 1; p.kp = 0.1; p.ki = 0.0; p.kd = 0.0; p.kv = 0.0;
        armed_ctrl(&q, &xq);
        int same = 1;
        for (int k = -20; k <= 20; k++) {
            ii.pitch = p.theta0 + k * 0.02; ii.pitch_rate = 0.0; ii.speed = 0.0; ii.steer = 0.0;
            ctrl_update(&p, &ii, &op);
            thr_ctrl_update(&q, &xq, &ii, &oq, LOOP_MS_DT);
            if (fabs(op.left - oq.o.left) > 1e-12 || fabs(op.right - oq.o.right) > 1e-12) same = 0;
        }
        CHECK(same, "deadband: with both offsets at the old 0.06 and dt = 1 ms, the outputs equal the polling controller's (41 inputs)");
    }

    /* ---- item 8: block-rest timer only while the wheels are near zero ---- */
    {
        ctrl_t c; thr_x_t x; ctrl_in_t in; thr_out_t o;
        armed_ctrl(&c, &x);
        in.pitch = c.stop_fwd - 0.5; in.pitch_rate = 0.0; in.steer = 0.0;
        in.speed = 1000.0;
        int tripped = 0;
        for (int i = 0; i < 3000; i++) { thr_ctrl_update(&c, &x, &in, &o, 0.001); if (c.tripped) tripped = 1; }
        CHECK(!tripped, "block rest: 3 s next to the stop with the wheels at 1000 edges/s does NOT trip");
        in.speed = 50.0;
        int at = -1;
        for (int i = 0; i < 3000 && at < 0; i++) { thr_ctrl_update(&c, &x, &in, &o, 0.001); if (c.tripped) at = i; }
        CHECK(at >= 990 && at <= 1010, "block rest: with the wheels near zero it trips after about 1000 ms");
        armed_ctrl(&c, &x);
        in.speed = 50.0;
        for (int i = 0; i < 900; i++) thr_ctrl_update(&c, &x, &in, &o, 0.001);
        in.speed = 1000.0;
        thr_ctrl_update(&c, &x, &in, &o, 0.001);
        in.speed = 50.0;
        for (int i = 0; i < 900; i++) thr_ctrl_update(&c, &x, &in, &o, 0.001);
        CHECK(!c.tripped, "block rest: the timer restarts when the wheels turn (900 ms + 900 ms with one fast pass between does not trip)");
    }

    printf(fails ? "\n%d CHECK(S) FAILED\n" : "\nALL THR_CTRL CHECKS PASSED\n", fails);
    return fails ? 1 : 0;
}
