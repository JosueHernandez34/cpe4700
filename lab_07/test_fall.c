/* Off-robot check of fall_ctrl.c: fake measurements, no hardware.  make check_fall */
#include <math.h>
#include <stdio.h>
#include "fall_ctrl.h"

static int fails = 0, checks = 0;
#define CHECK(cond, msg) do { checks++; if (!(cond)) { fails++; printf("FAIL: %s\n", msg); } else printf("ok:   %s\n", msg); } while (0)

static long t;

static void step(fall_t *f, ctrl_t *c, fall_in_t *in, fall_out_t *o) { in->t_ms = t++; fall_step(f, c, in, o); }

/* Fresh controller + fall guard, held at theta0 until it is balancing. */
static void balancing(fall_t *f, ctrl_t *c, fall_in_t *in, fall_out_t *o)
{
    ctrl_init(c);
    fall_init(f);
    t = 1000;
    *in = (fall_in_t){ 0, c->theta0, 0.0, 0.0, 0 };
    for (int i = 0; i < ARM_HOLD_MS + 5; i++) step(f, c, in, o);
}

int main(void)
{
    fall_t f; ctrl_t c; fall_in_t in; fall_out_t o;

    /* Arming */
    ctrl_init(&c); fall_init(&f); t = 0;
    in = (fall_in_t){ 0, c.theta0, 0, 0, 0 };
    for (int i = 0; i < ARM_HOLD_MS - 1; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_WAIT_ARM && o.left == 0.0, "motors off while waiting to arm");
    for (int i = 0; i < 5; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE && o.live, "balancing after the hold time");

    /* Small lean: still the PID, motors drive forward on a forward lean */
    balancing(&f, &c, &in, &o);
    in.pitch = c.theta0 + 2.0; step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE && o.left > 0.0, "2 deg forward lean: PID drives forward, no fall");

    /* Angle fall, forward: braking starts on that very pass and opposes the wheel speed */
    balancing(&f, &c, &in, &o);
    in.pitch = c.theta0 + FALL_DEG_DEF + 0.1; in.speed = 2000.0; in.count = 500; step(&f, &c, &in, &o);
    CHECK(o.fell && f.state == FS_BRAKE && f.rec.reason == FALL_ANGLE, "past fall_deg: ANGLE fall, BRAKE");
    CHECK(o.left < 0.0 && o.right < 0.0, "brake duty is backward while the wheels run forward");
    CHECK(fabs(o.left) <= BRAKE_MAX_DUTY + 1e-9, "brake duty clamped to brake_max");
    CHECK(c.integral == 0.0 && !c.armed, "PID integral cleared and disarmed at the fall");
    in.speed = -2000.0; step(&f, &c, &in, &o);
    CHECK(o.left > 0.0, "brake duty forward while the wheels run backward");
    in.speed = 400.0; step(&f, &c, &in, &o);
    CHECK(fabs(o.left - (-BRAKE_K * 400.0)) < 1e-9, "brake duty proportional to speed below the clamp");

    /* Brake ends when the wheel has stopped for done_ms */
    in.speed = 50.0; in.count = 900;
    for (int i = 0; i < BRAKE_DONE_MS; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BRAKE, "still braking before done_ms of standstill");
    step(&f, &c, &in, &o);
    CHECK(o.done && f.state == FS_OFF && o.left == 0.0 && f.rec.brake_end == BRAKE_STOPPED, "wheel stopped: motors OFF, STOPPED");
    CHECK(f.rec.travel == 400, "distance travelled after detection recorded");
    CHECK(f.n_falls == 1 && f.rec.n == 1, "fall counted");

    /* Lying on the wedge: stays off */
    in.pitch = c.theta0 + 9.0; in.speed = 0.0;
    for (int i = 0; i < 3000; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_OFF && o.left == 0.0 && o.right == 0.0, "on the wedge: motors stay off");

    /* Stood back up: arms and balances again */
    in.pitch = c.theta0;
    for (int i = 0; i < ARM_HOLD_MS + 5; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE && o.live, "stood up: arms and balances again");

    /* Brake timeout */
    balancing(&f, &c, &in, &o);
    in.pitch = c.theta0 - FALL_DEG_DEF - 0.5; in.speed = -3000.0; step(&f, &c, &in, &o);
    for (int i = 0; i < BRAKE_MAX_MS + 2 && f.state == FS_BRAKE; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_OFF && f.rec.brake_end == BRAKE_TIMEOUT, "wheel never stops: brake times out, motors OFF");

    /* No-brake mode: cut at once */
    balancing(&f, &c, &in, &o); f.brake_on = 0;
    in.pitch = c.theta0 + FALL_DEG_DEF + 1; in.speed = 2000.0; step(&f, &c, &in, &o);
    CHECK(o.fell && o.done && f.state == FS_OFF && o.left == 0.0 && f.rec.brake_end == BRAKE_SKIPPED, "brake off: motors cut on the fall pass");

    /* Stop margin: back wedge caught before |dev| reaches fall_deg */
    balancing(&f, &c, &in, &o);
    double lo = c.stop_fwd > c.stop_back ? c.stop_back : c.stop_fwd;
    in.pitch = lo + FALL_STOP_MARGIN - 0.05;
    if (fabs(in.pitch - c.theta0) <= FALL_DEG_DEF) {
        step(&f, &c, &in, &o);
        CHECK(o.fell && f.rec.reason == FALL_STOP, "near the back stop: STOP fall before fall_deg");
    } else {
        printf("skip: back stop margin is beyond fall_deg with these defaults\n");
    }

    /* A stop only 2.4 deg from the balance angle (the 12/7 case after re-zeroing): balancing must not look like a fall */
    balancing(&f, &c, &in, &o);
    c.stop_back = c.theta0 - 2.44; c.stop_fwd = c.theta0 + 9.0; fall_reset(&f); ctrl_rearm(&c);
    for (int i = 0; i < ARM_HOLD_MS + 5; i++) step(&f, &c, &in, &o);
    in.pitch = c.theta0 - 0.5; for (int i = 0; i < 500; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE && !f.n_falls, "stop 2.4 deg away: 0.5 deg toward it while balancing is not a fall");
    in.pitch = c.theta0 - 2.0; step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE, "stop 2.4 deg away: 2 deg toward it is still not a fall");
    in.pitch = c.theta0 - FALL_STOP_MIN_DEV - 0.05; step(&f, &c, &in, &o);
    CHECK(o.fell && f.rec.reason == FALL_STOP, "stop 2.4 deg away: trips at the minimum deviation");

    /* Tuning window: stops ignored, balance angle anywhere in +/-3 deg (negative too), saved stops untouched */
    for (double th = -3.0; th <= 3.0001; th += 1.5) {
        ctrl_init(&c); fall_init(&f); t = 1000; c.theta0 = th; c.use_stops = 0;
        c.stop_back = -2.7; c.stop_fwd = 12.9;           /* the real stops from pitch_zero.txt: far closer to some angles than the margins allow */
        in = (fall_in_t){ 0, th, 0.0, 0.0, 0, 0 };
        for (int i = 0; i < ARM_HOLD_MS + 5; i++) step(&f, &c, &in, &o);
        in.pitch = th - 1.0; for (int i = 0; i < 1500; i++) step(&f, &c, &in, &o);
        char m[96]; snprintf(m, sizeof m, "theta0 %+.1f with the stops ignored: arms, balances, no false fall", th);
        CHECK(f.state == FS_BALANCE && f.n_falls == 0 && c.stops_valid && c.stop_back == -2.7, m);
    }

    /* Saturation */
    balancing(&f, &c, &in, &o);
    in.pitch = c.theta0 + 4.9; in.rate = 0; c.kp = 1.0;     /* huge Kp: output pinned at the ceiling, angle still inside */
    for (int i = 0; i < FALL_SAT_MS - 2; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE, "at the ceiling, shorter than sat_ms: no fall");
    step(&f, &c, &in, &o); step(&f, &c, &in, &o); step(&f, &c, &in, &o);
    CHECK(f.rec.reason == FALL_SAT && f.state == FS_BRAKE, "at the ceiling for sat_ms: SAT fall");

    /* Speed runaway */
    balancing(&f, &c, &in, &o);
    in.speed = FALL_RUN_SPEED + 100;
    for (int i = 0; i < FALL_RUN_MS - 2; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE, "fast wheels, shorter than run_ms: no fall");
    in.speed = -(FALL_RUN_SPEED + 100); step(&f, &c, &in, &o);
    in.speed = FALL_RUN_SPEED + 100;
    for (int i = 0; i < FALL_RUN_MS - 2; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE, "direction change restarts the runaway timer");
    for (int i = 0; i < 5; i++) step(&f, &c, &in, &o);
    CHECK(f.rec.reason == FALL_SPEED && f.state == FS_BRAKE, "one direction for run_ms: SPEED fall");

    /* IMU failure */
    balancing(&f, &c, &in, &o);
    in.pitch = 170.0; step(&f, &c, &in, &o);
    CHECK(o.imu_bad && o.left == 0.0 && o.right == 0.0 && f.state == FS_OFF, "failed IMU read: motors off, flagged");
    balancing(&f, &c, &in, &o);
    in.pitch = NAN; step(&f, &c, &in, &o);
    CHECK(o.imu_bad && o.left == 0.0, "NaN pitch: motors off, flagged");

    /* The run-19 fall (12/2, theta0 +1.4): left the band at -3, was at -5.8 and -1000 edges/s 160 ms later */
    balancing(&f, &c, &in, &o); c.theta0 = 1.4;
    double pts[][2] = { { -2.96, 78 }, { -4.0, -500 }, { -5.0, -800 }, { -5.77, -1023 }, { -7.77, -1462 } };
    int caught = -1;
    for (int k = 0; k < 5 && caught < 0; k++) {
        in.pitch = pts[k][0]; in.speed = pts[k][1]; step(&f, &c, &in, &o);
        if (o.fell) caught = k;
    }
    printf("      run 19 replay: caught at pitch %.2f (%s)\n", caught >= 0 ? pts[caught][0] : NAN, fall_reason_name(f.rec.reason));
    CHECK(caught >= 0 && pts[caught][0] > -7.0, "run 19 replay: fall caught before the back wedge");

    /* Today's theta0: a slow lean onto either stop is caught before it lands on it */
    for (int dir = -1; dir <= 1; dir += 2) {
        balancing(&f, &c, &in, &o);
        double stop = dir > 0 ? c.stop_fwd : c.stop_back, at = NAN;
        for (double p = c.theta0; dir > 0 ? p < stop + 1 : p > stop - 1; p += dir * 0.05) {
            in.pitch = p; step(&f, &c, &in, &o);
            if (o.fell) { at = p; break; }
        }
        printf("      theta0 %+.1f: lean %s caught at %+.2f, stop at %+.2f\n", c.theta0, dir > 0 ? "forward" : "back", at, stop);
        CHECK(isfinite(at) && fabs(stop - at) >= FALL_STOP_MARGIN - 0.06, dir > 0 ? "forward lean caught >= stop_margin before the stop" : "back lean caught >= stop_margin before the stop");
    }

    /* Hold + drive with "Brake and park on a fall" off: no fall is declared, the PID keeps driving (also on a wedge) */
    balancing(&f, &c, &in, &o); f.no_detect = 1;
    in.pitch = c.theta0 + FALL_DEG_DEF + 3.0; in.speed = 3000.0; in.count = 500;
    for (int i = 0; i < 600; i++) step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE && o.live && o.left > 0.0 && !o.fell, "no_detect: past the fall angle, fast wheels, 600 ms: still the PID, driving toward the lean");
    in.pitch = c.theta0 - 11.0; in.speed = -500.0; step(&f, &c, &in, &o);
    CHECK(f.state == FS_BALANCE && o.live && o.left < 0.0, "no_detect: resting on the back wedge, the PID keeps driving back");
    in.pitch = 170.0; step(&f, &c, &in, &o);
    CHECK(o.imu_bad && !o.live, "no_detect: a bad IMU read still stops the motors");

    printf("\n%d/%d checks passed\n", checks - fails, checks);
    return fails ? 1 : 0;
}
