/* Off-robot check of the Lab 07 control logic with fake measurements. */
#include <math.h>
#include <stdio.h>
#include "balance_ctrl.h"

static int fails;
#define CHECK(cond, msg) do { if (!(cond)) { printf("FAIL: %s\n", msg); fails++; } \
                              else printf("ok:   %s\n", msg); } while (0)

static ctrl_t armed_ctrl(void)
{
    ctrl_t c; ctrl_in_t in = { THETA0_DEG, 0, 0, 0 }; ctrl_out_t o;
    ctrl_init(&c);
    for (int i = 0; i < ARM_HOLD_MS + 5; i++) ctrl_update(&c, &in, &o);
    return c;
}

int main(void)
{
    ctrl_out_t o;
    ctrl_in_t in = { THETA0_DEG, 0, 0, 0 };

    /* Arming: off until held in the band long enough. */
    ctrl_t c; ctrl_init(&c);
    int live = 0;
    for (int i = 0; i < ARM_HOLD_MS - 1; i++) live |= ctrl_update(&c, &in, &o);
    CHECK(!live && o.left == 0.0, "motors off before the arming hold time");
    c = armed_ctrl();
    CHECK(ctrl_update(&c, &in, &o) == 1, "motors live after the hold time");

    /* Forward lean drives forward (positive duty), backward lean drives back. */
    in.pitch = THETA0_DEG + 3; ctrl_update(&c, &in, &o);
    CHECK(o.left > 0 && o.right > 0 && o.left == o.right, "forward lean gives equal positive duty");
    c = armed_ctrl(); in.pitch = THETA0_DEG - 3; ctrl_update(&c, &in, &o);
    CHECK(o.left < 0 && o.right < 0, "backward lean gives negative duty");

    /* P term size: Kp * 3 deg, DRIVE_SIGN applied (first sample, I and D tiny). */
    c = armed_ctrl(); in.pitch = THETA0_DEG + 3; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pid_output - KP * 3.0) < 1e-3, "P output equals Kp * error");

    /* D term opposes a forward rotation of the pitch (extra forward duty when falling forward). */
    c = armed_ctrl(); in.pitch = THETA0_DEG; in.pitch_rate = 10; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pid_output - KD * 10.0) < 1e-3, "D output equals Kd * pitch rate");
    in.pitch_rate = 0;

    /* Clamp: big error stays within MAX_DUTY, and left/right clamp separately with steering. */
    c = armed_ctrl(); in.pitch = CUT_FWD_DEG - 0.1; in.pitch_rate = 400; in.steer = 1;
    ctrl_update(&c, &in, &o);
    CHECK(fabs(o.left) <= MAX_DUTY && fabs(o.right) <= MAX_DUTY, "left and right never exceed MAX_DUTY");
    in.pitch_rate = 0; in.steer = 0;

    /* Deadband: a tiny error still gives at least the Lab 04 deadband duty. */
    c = armed_ctrl(); in.pitch = THETA0_DEG + 1.0; ctrl_update(&c, &in, &o);
    CHECK(o.left >= DEADBAND_DUTY && o.pid_output < DEADBAND_DUTY, "deadband compensation lifts a small output");
    c = armed_ctrl(); in.pitch = THETA0_DEG; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.left) < 1e-9, "zero error gives zero duty (no deadband chatter at zero)");

    /* Deadband switch (tuning window): off leaves the PID output untouched. */
    c = armed_ctrl(); c.deadband_on = 0; in.pitch = THETA0_DEG + 2.0; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.left - o.pid_output) < 1e-12 && fabs(o.right - o.pid_output) < 1e-12, "deadband off: wheel commands equal the PID output");
    c = armed_ctrl(); c.deadband_on = 0; in.pitch = THETA0_DEG - 2.0; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.left - o.pid_output) < 1e-12 && o.left < 0, "deadband off works in reverse too");
    c = armed_ctrl(); in.pitch = THETA0_DEG + 2.0; ctrl_update(&c, &in, &o);
    CHECK(o.left > o.pid_output, "deadband on (the default) still lifts the output");
    ctrl_init(&c);
    CHECK(c.deadband_on == 1, "deadband compensation is on by default");
    in.pitch = THETA0_DEG;

    /* Modes: free balance ignores the sticks (the speed loop holds speed 0), hold + drive uses them. */
    CHECK(ctrl_mode_kv(MODE_FREE, 0.001) == 0.001 && ctrl_mode_kv(MODE_DRIVE, 0.001) == 0.001, "the speed loop (Kv) is active in both modes");
    CHECK(ctrl_mode_speed_target(MODE_FREE, 500.0, -1.0) == 0.0, "free balance: typed speed and left stick are ignored");
    CHECK(ctrl_mode_speed_target(MODE_DRIVE, 500.0, 0.0) == 0.0 && ctrl_mode_speed_target(MODE_DRIVE, 0.0, 0.0) == 0.0, "hold + drive: stick centred (or no pad) = sit still, whatever the speed value says");
    CHECK(fabs(ctrl_mode_speed_target(MODE_DRIVE, 500.0, -1.0) - 500.0) < 1e-9 && fabs(ctrl_mode_speed_target(MODE_DRIVE, 500.0, 0.5) + 250.0) < 1e-9, "hold + drive: the stick scales the speed value (full stick = the value)");
    CHECK(fabs(ctrl_mode_speed_target(MODE_DRIVE, 0.0, -1.0) - SPEED_MAX) < 1e-9, "hold + drive: speed value 0 means full stick = SPEED_MAX");
    CHECK(ctrl_mode_steer(MODE_FREE, -1.0) == 0.0 && ctrl_mode_steer(MODE_DRIVE, -1.0) == ROBOT_STEER_SIGN, "right stick steers only in hold + drive");

    /* Steering: uL = u - usteer, uR = u + usteer. */
    c = armed_ctrl(); in.pitch = THETA0_DEG + 1; in.steer = 1; ctrl_update(&c, &in, &o);
    CHECK(o.right == o.left, "no steering at a standstill (speed command 0): the robot does not pivot");
    c = armed_ctrl(); c.speed_cmd = STEER_FULL_SPEED; ctrl_update(&c, &in, &o);
    CHECK(fabs((o.right - o.left) - 2 * STEER_DUTY) < 1e-9, "steering splits the wheels by 2 * STEER_DUTY at full steering speed");
    c = armed_ctrl(); c.speed_cmd = 0.5 * STEER_FULL_SPEED; ctrl_update(&c, &in, &o);
    CHECK(fabs((o.right - o.left) - STEER_DUTY) < 1e-9, "steering is half strength at half the steering speed");
    c = armed_ctrl(); c.speed_cmd = -STEER_FULL_SPEED; ctrl_update(&c, &in, &o);
    CHECK(fabs((o.right - o.left) - 2 * STEER_DUTY) < 1e-9, "steering strength depends on |speed|, so reverse works too");
    in.steer = 0;

    /* Joysticks: left stick up (LY negative) is forward, right stick left (RX negative) is a left turn. */
    CHECK(ctrl_stick_speed(-1.0) == SPEED_MAX && ctrl_stick_speed(1.0) == -SPEED_MAX, "left stick up = forward, down = reverse, full = SPEED_MAX");
    CHECK(ctrl_stick_speed(0.0) == 0.0 && fabs(ctrl_stick_speed(-0.5) - 0.5 * SPEED_MAX) < 1e-9, "stick speed is proportional and zero at centre");
    CHECK(ctrl_stick_steer(-1.0) == ROBOT_STEER_SIGN && ctrl_stick_steer(1.0) == -ROBOT_STEER_SIGN && ctrl_stick_steer(0.0) == 0.0,
          "right stick left = left turn, right = right turn, zero at centre");
    CHECK(fabs(ctrl_stick_steer(-3.0)) <= 1.0, "steering stays within +/-1");

    /* Speed command ramps at SPEED_SLEW and clamps. */
    c = armed_ctrl(); ctrl_set_speed(&c, SPEED_MAX, 0.001);
    CHECK(fabs(c.speed_cmd - SPEED_SLEW * 0.001) < 1e-9, "speed command moves at most SPEED_SLEW * dt per pass");
    for (int i = 0; i < 5000; i++) ctrl_set_speed(&c, 10 * SPEED_MAX, 0.001);
    CHECK(c.speed_cmd == SPEED_MAX, "speed command clamps at SPEED_MAX");
    for (int i = 0; i < 5000; i++) ctrl_set_speed(&c, -10 * SPEED_MAX, 0.001);
    CHECK(c.speed_cmd == -SPEED_MAX, "reverse command clamps at -SPEED_MAX");
    ctrl_zero_speed(&c);
    CHECK(c.speed_cmd == 0.0, "zero command resets the speed");

    /* Speed to pitch target: forward command leans forward, limited to the range. */
    c = armed_ctrl(); in.pitch = THETA0_DEG; c.speed_cmd = 200.0;
    ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pitch_target - (THETA0_DEG + KV * 200.0)) < 1e-9, "forward speed command raises the pitch target");
    c.speed_cmd = SPEED_MAX; in.speed = -100000; ctrl_update(&c, &in, &o);
    double top = THETA0_DEG + PITCH_TARGET_RANGE;
    double half_cut = 0.5 * (CUT_FWD_DEG < CUT_BACK_DEG ? CUT_FWD_DEG : CUT_BACK_DEG);
    if (top > half_cut) top = half_cut;
    CHECK(fabs(o.pitch_target - top) < 1e-9, "pitch target clamps to theta0 + range and to half the cutoff");
    in.speed = 0;
    c = armed_ctrl(); ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pitch_target - THETA0_DEG) < 1e-9, "zero command and zero speed keep target at theta0");

    /* Outer speed loop catches a roll-away: wheels rolling forward at speed 0 command lean the target BACK, and the
     * range setting limits it. */
    c = armed_ctrl(); in.pitch = THETA0_DEG; in.speed = 1000.0; c.speed_cmd = 0.0; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pitch_target - (THETA0_DEG - KV * 1000.0)) < 1e-9 && o.pitch_target < THETA0_DEG, "rolling forward at command 0 leans the target back");
    in.speed = -1000.0; ctrl_update(&c, &in, &o);
    CHECK(o.pitch_target > THETA0_DEG, "rolling backward at command 0 leans the target forward");
    c = armed_ctrl(); c.kv_range = 1.0; in.speed = 100000.0; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pitch_target - (THETA0_DEG - 1.0)) < 1e-9, "speed loop limit (kv_range) sets how far the target can move");
    in.speed = 0;

    /* Anti-windup: a long constant error cannot push the I term past I_LIMIT. */
    c = armed_ctrl(); in.pitch = THETA0_DEG + 4;
    for (int i = 0; i < 60000; i++) ctrl_update(&c, &in, &o);
    CHECK(fabs(KI * c.integral) <= I_LIMIT + 1e-9, "integral term stays within I_LIMIT");

    /* Kv can be switched off: no speed-to-pitch hold. */
    c = armed_ctrl(); c.kv = 0.0; c.speed_cmd = 1000.0; in.pitch = THETA0_DEG; in.steer = 0; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pitch_target - THETA0_DEG) < 1e-9, "Kv 0: pitch target stays at theta0");

    /* Gains can be overridden at run time (P only, then P+D, then P+D+I). */
    c = armed_ctrl(); c.kd = 0.0; c.ki = 0.0; in.pitch = THETA0_DEG + 3; in.pitch_rate = 50;
    ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pid_output - KP * 3.0) < 1e-3 && c.integral == 0.0, "P only: no D or I contribution");
    c = armed_ctrl(); c.kd = 0.01; c.ki = 0.0; in.pitch = THETA0_DEG; in.pitch_rate = 10; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pid_output - 0.01 * 10.0) < 1e-3, "overridden Kd is used");
    in.pitch_rate = 0;

    /* Runtime balance angle (tuning window) and re-arm after a trip. */
    c = armed_ctrl(); c.theta0 = 3.0; in.pitch = 3.0; in.pitch_rate = 0; in.steer = 0; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pitch_target - 3.0) < 1e-9 && fabs(o.error) < 1e-9, "balance angle can be changed at run time");
    c = armed_ctrl(); in.pitch = CUT_FWD_DEG + 1; ctrl_update(&c, &in, &o);
    CHECK(c.tripped, "trip before re-arm");
    ctrl_rearm(&c); in.pitch = THETA0_DEG; live = ctrl_update(&c, &in, &o);
    CHECK(!c.tripped && !c.armed && !live, "re-arm clears the trip and waits to arm again, gains kept");
    for (int i = 0; i < ARM_HOLD_MS + 5; i++) live = ctrl_update(&c, &in, &o);
    CHECK(live, "after re-arm the motors go live again once held near the angle");

    /* Block rest: sitting near a stop, hardly moving, for 1 s cuts the motors; moving does not. */
    c = armed_ctrl(); in.pitch = c.stop_fwd - 1.0; in.pitch_rate = 0;
    for (int i = 0; i < BLOCK_REST_MS - 2; i++) ctrl_update(&c, &in, &o);
    CHECK(!c.tripped, "no block-rest trip before 1 s");
    for (int i = 0; i < 5; i++) ctrl_update(&c, &in, &o);
    CHECK(c.tripped && o.left == 0.0, "resting near the forward stop for 1 s trips");
    c = armed_ctrl(); in.pitch = c.stop_back + 1.0;
    for (int i = 0; i < BLOCK_REST_MS + 5; i++) ctrl_update(&c, &in, &o);
    CHECK(c.tripped, "resting near the back stop also trips");
    c = armed_ctrl(); in.pitch = c.stop_fwd - 1.0; in.pitch_rate = 20;
    for (int i = 0; i < 3 * BLOCK_REST_MS; i++) ctrl_update(&c, &in, &o);
    CHECK(!c.tripped, "moving near a stop does not trip");
    c = armed_ctrl(); in.pitch = THETA0_DEG; in.pitch_rate = 0;
    for (int i = 0; i < 3 * BLOCK_REST_MS; i++) ctrl_update(&c, &in, &o);
    CHECK(!c.tripped, "balancing still at theta0 does not trip");
    in.pitch_rate = 0;

    /* No stops saved (stopper removed): the block-rest trip is off, balancing near any angle is fine. */
    c = armed_ctrl(); ctrl_set_stops(&c, NAN, NAN); in.pitch = THETA0_DEG; in.pitch_rate = 0;
    for (int i = 0; i < 3 * BLOCK_REST_MS; i++) ctrl_update(&c, &in, &o);
    CHECK(!c.tripped && !c.stops_valid, "no stops: block-rest trip is off");

    /* Before arming, a tilted robot just stays off; it does not trip or end the run. */
    ctrl_init(&c); in.pitch = CUT_FWD_DEG + 20; in.pitch_rate = 0;
    live = ctrl_update(&c, &in, &o);
    CHECK(!live && !c.tripped && o.left == 0.0, "tilted before arming: motors off, no trip");

    /* Tip-over: cuts the motors and latches, even if the pitch returns. */
    c = armed_ctrl(); in.pitch = CUT_FWD_DEG + 1; ctrl_update(&c, &in, &o);
    CHECK(c.tripped && o.left == 0.0 && o.right == 0.0, "tip-over cuts both motors");
    in.pitch = THETA0_DEG; live = ctrl_update(&c, &in, &o);
    CHECK(!live && o.left == 0.0, "tip-over stays latched");
    c = armed_ctrl(); in.pitch = -CUT_BACK_DEG - 1; ctrl_update(&c, &in, &o);
    CHECK(c.tripped, "backward tip-over also trips");
    c = armed_ctrl(); in.pitch = NAN; ctrl_update(&c, &in, &o);
    CHECK(c.tripped, "NaN pitch trips the safety");

    /* standstill vs driving gain sets */
    CHECK(ctrl_drive_weight(0.0) == 0.0, "no speed command: standstill gains only");
    CHECK(fabs(ctrl_drive_weight(150.0) - 0.5) < 1e-12 && fabs(ctrl_drive_weight(-150.0) - 0.5) < 1e-12, "half the blend speed, either direction: halfway");
    CHECK(ctrl_drive_weight(DRIVE_GAIN_BLEND) == 1.0 && ctrl_drive_weight(5000.0) == 1.0, "at or above the blend speed: driving gains only");
    CHECK(fabs(ctrl_blend(0.037, 0.05, 0.0) - 0.037) < 1e-12 && fabs(ctrl_blend(0.037, 0.05, 1.0) - 0.05) < 1e-12, "blend ends are the two sets");
    CHECK(ctrl_blend(0.037, 0.037, 0.6) == 0.037, "equal sets: blending changes nothing");
    /* speed feedforward (12/9): off by default; used only while driving or off the balance angle; held below KFF_MAX */
    c = armed_ctrl(); CHECK(c.kff == 0.0, "kff default is 0 (feedforward off)");
    in.pitch = THETA0_DEG; in.pitch_rate = 0; in.speed = 1000.0;
    c = armed_ctrl(); ctrl_update(&c, &in, &o); double base = o.pid_output;
    c = armed_ctrl(); c.kff = 0.0001; ctrl_update(&c, &in, &o);
    CHECK(fabs(o.pid_output - base) < 1e-12, "sitting still on the balance angle: kff adds nothing");
    c = armed_ctrl(); c.kff = 0.0001; c.speed_cmd = DRIVE_GAIN_BLEND; ctrl_update(&c, &in, &o);
    { ctrl_t c0 = armed_ctrl(); c0.speed_cmd = DRIVE_GAIN_BLEND; ctrl_out_t o0; ctrl_update(&c0, &in, &o0);
      CHECK(fabs((o.pid_output - o0.pid_output) - 0.0001 * 1000.0) < 1e-9, "driving (speed command at the blend speed): full kff * measured speed"); }
    c = armed_ctrl(); c.kff = 0.0001; c.speed_cmd = -DRIVE_GAIN_BLEND; in.speed = -1000.0; ctrl_update(&c, &in, &o);
    { ctrl_t c0 = armed_ctrl(); c0.speed_cmd = -DRIVE_GAIN_BLEND; ctrl_out_t o0; ctrl_update(&c0, &in, &o0);
      CHECK(o.pid_output < o0.pid_output, "driving backward: reverse feedforward"); }
    in.speed = 1000.0; in.pitch = THETA0_DEG + KFF_DEV_FULL_DEG;
    c = armed_ctrl(); ctrl_update(&c, &in, &o); double base2 = o.pid_output;
    c = armed_ctrl(); c.kff = 0.0001; ctrl_update(&c, &in, &o);
    CHECK(fabs((o.pid_output - base2) - 0.0001 * 1000.0) < 1e-9, "far off the balance angle: full kff");
    c = armed_ctrl(); c.kff = 0.01; ctrl_update(&c, &in, &o);
    CHECK(fabs((o.pid_output - base2) - KFF_MAX * 1000.0) < 1e-9, "kff above KFF_MAX is held at KFF_MAX");
    CHECK(ctrl_kff_scale(0.0, 0.0) == 0.0 && ctrl_kff_scale(0.0, KFF_DEV_START_DEG) == 0.0, "scale 0 at a standstill within the start band");
    CHECK(fabs(ctrl_kff_scale(0.0, 0.5 * (KFF_DEV_START_DEG + KFF_DEV_FULL_DEG)) - 0.5) < 1e-12 && fabs(ctrl_kff_scale(150.0, 0.0) - 0.5) < 1e-12, "scale fades in halfway at half the deviation or half the blend speed");
    in.speed = 0.0; in.pitch = THETA0_DEG;
    /* outer loop threshold: standstill Kv inside it, driving Kv at or above it */
    CHECK(ctrl_outer_weight(0.0, 300.0) == 0.0 && ctrl_outer_weight(299.0, 300.0) == 0.0 && ctrl_outer_weight(-299.0, 300.0) == 0.0, "outer loop: standstill values inside the threshold, either direction");
    CHECK(ctrl_outer_weight(300.0, 300.0) == 1.0 && ctrl_outer_weight(-800.0, 300.0) == 1.0, "outer loop: driving values at and above the threshold");
    CHECK(ctrl_outer_weight(0.0, 0.0) == 1.0 && ctrl_outer_weight(NAN, 300.0) == 0.0, "threshold 0 = always driving values; a non-finite command stays standstill");
    /* integral reset threshold */
    c = armed_ctrl(); in.pitch = THETA0_DEG + 3.0; in.pitch_rate = 0;
    for (int i = 0; i < 1000; i++) ctrl_update(&c, &in, &o);        /* 1 s at 3 deg: integral about 3 deg*s */
    CHECK(fabs(c.integral) > 2.9, "no reset threshold (0): the integral keeps building");
    c = armed_ctrl(); c.i_reset = 1.0;
    for (int i = 0; i < 1000; i++) { ctrl_update(&c, &in, &o); if (fabs(c.integral) > 1.0 + 1e-9) break; }
    CHECK(fabs(c.integral) <= 1.0 + 1e-9, "reset threshold 1.0: the integral never stays above it");
    c = armed_ctrl(); c.i_reset = 1.0;
    int reset_seen = 0; double prev = 0;
    for (int i = 0; i < 1000; i++) { ctrl_update(&c, &in, &o); if (fabs(c.integral) < fabs(prev)) reset_seen = 1; prev = c.integral; }
    CHECK(reset_seen, "reset threshold: the integral drops back to 0 when it passes the threshold");
    in.pitch = THETA0_DEG;
    /* integral decay instead of reset, and Kv damping while rocking */
    c = armed_ctrl(); c.i_reset = 1.0; c.i_decay_s = 1.0; in.pitch = THETA0_DEG + 3.0; in.pitch_rate = 0;
    double peak = 0, after = 0;
    for (int i = 0; i < 1000; i++) { ctrl_update(&c, &in, &o); if (fabs(c.integral) > peak) peak = fabs(c.integral); }
    after = fabs(c.integral);
    CHECK(peak > 1.0 && after > 0.5 && after < 3.0, "decay time > 0: above the ceiling the integral is pulled back gradually, not set to 0");
    c = armed_ctrl(); in.pitch = THETA0_DEG; in.speed = 600.0; in.pitch_rate = 0;
    ctrl_update(&c, &in, &o); double tgt_full = o.pitch_target;
    c = armed_ctrl(); c.kv_damp_rate = 10.0; in.pitch_rate = 30.0;                  /* rocking fast: smoothed rate well above twice 10 deg/s */
    for (int i = 0; i < 3000; i++) ctrl_update(&c, &in, &o);
    CHECK(c.kv_scale == 0.0, "Kv damping: Kv factor goes to 0 when the pitch rate stays above twice the setting");
    in.pitch_rate = 0.0; in.pitch = THETA0_DEG; in.speed = 600.0;
    c = armed_ctrl(); c.kv_damp_rate = 10.0; ctrl_update(&c, &in, &o);
    CHECK(c.kv_scale == 1.0 && fabs(o.pitch_target - tgt_full) < 1e-9, "Kv damping: calm robot keeps full Kv");
    c = armed_ctrl(); ctrl_update(&c, &in, &o);
    CHECK(c.kv_scale == 1.0, "Kv damping off (0): factor stays 1 whatever the rate");
    in.speed = 0.0;
    printf("%s\n", fails ? "SOME CHECKS FAILED" : "ALL CHECKS PASSED");
    return fails != 0;
}
