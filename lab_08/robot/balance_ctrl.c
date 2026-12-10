#include <math.h>
#include "balance_ctrl.h"

static double clamp(double x, double lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

void ctrl_init(ctrl_t *c)
{
    c->theta0 = THETA0_DEG;
    c->kv = KV;
    c->kp = KP;
    c->ki = KI;
    c->kd = KD;
    c->kff = KFF;
    c->i_reset = 0.0;
    c->i_decay_s = 0.0;
    c->kv_damp_rate = 0.0;
    c->osc = 0.0;
    c->kv_scale = 1.0;
    c->integral = 0.0;
    c->speed_cmd = 0.0;
    c->armed = 0;
    c->tripped = 0;
    c->in_band_ms = 0;
    c->block_rest_ms = 0;
    c->deadband_on = 1;
    c->deadband_duty = DEADBAND_DUTY;
    c->max_duty = MAX_DUTY;
    c->kv_range = PITCH_TARGET_RANGE;
    c->stops_valid = 1;
    c->use_stops = 1;
    c->stop_fwd  = STOP_FWD_RAW_DEG  - PITCH_ZERO_DEFAULT_DEG;
    c->stop_back = STOP_BACK_RAW_DEG - PITCH_ZERO_DEFAULT_DEG;
}

void ctrl_rearm(ctrl_t *c)
{
    c->osc = 0.0;
    c->kv_scale = 1.0;
    c->integral = 0.0;
    c->speed_cmd = 0.0;
    c->armed = 0;
    c->tripped = 0;
    c->in_band_ms = 0;
    c->block_rest_ms = 0;
}

void ctrl_set_stops(ctrl_t *c, double fwd, double back)
{
    if (isfinite(fwd) && isfinite(back)) {
        c->stop_fwd = fwd;
        c->stop_back = back;
        c->stops_valid = 1;
    } else {
        c->stops_valid = 0;
    }
}

double ctrl_stick_speed(double ly)
{
    return clamp(-ly * SPEED_MAX, SPEED_MAX);
}

double ctrl_stick_steer(double rx)
{
    return clamp(-rx * ROBOT_STEER_SIGN, 1.0);
}

double ctrl_drive_weight(double speed_cmd)
{
    double w = fabs(speed_cmd) / DRIVE_GAIN_BLEND;
    return isfinite(w) ? (w > 1.0 ? 1.0 : w) : 0.0;
}

double ctrl_outer_weight(double speed_cmd, double threshold)
{
    if (!isfinite(speed_cmd)) return 0.0;
    return (threshold <= 0.0 || fabs(speed_cmd) >= threshold) ? 1.0 : 0.0;
}

double ctrl_blend(double standstill, double driving, double w)
{
    return standstill + (driving - standstill) * w;
}

double ctrl_kff_scale(double speed_cmd, double pitch_off_deg)
{
    double drive = ctrl_drive_weight(speed_cmd);
    double dev = (fabs(pitch_off_deg) - KFF_DEV_START_DEG) / (KFF_DEV_FULL_DEG - KFF_DEV_START_DEG);
    dev = isfinite(dev) ? (dev < 0.0 ? 0.0 : (dev > 1.0 ? 1.0 : dev)) : 1.0;
    return drive > dev ? drive : dev;
}

double ctrl_mode_kv(int mode, double kv)
{
    (void)mode;       /* the outer speed loop (Kv) runs in every mode: free balance holds speed 0, hold + drive holds the stick's speed. Only the feedforward is left out of free balance (main.c) */
    return kv;
}

double ctrl_mode_speed_target(int mode, double typed_speed, double ly)
{
    if (mode != MODE_DRIVE) return 0.0;
    /* Hold + drive sits still until the stick moves (12/9, Josue). typed_speed is only the speed at full stick (0 = SPEED_MAX). */
    double full = (typed_speed > 0.0 && typed_speed < SPEED_MAX) ? typed_speed : SPEED_MAX;
    return clamp(-ly * full, SPEED_MAX);
}

double ctrl_mode_steer(int mode, double rx)
{
    return mode == MODE_DRIVE ? ctrl_stick_steer(rx) : 0.0;
}

void ctrl_set_speed(ctrl_t *c, double target, double dt)
{
    target = clamp(target, SPEED_MAX);
    double step = SPEED_SLEW * dt;
    double d = target - c->speed_cmd;
    c->speed_cmd += clamp(d, step);
}

double ctrl_steer_scale(const ctrl_t *c)
{
    double s = fabs(c->speed_cmd) / STEER_FULL_SPEED;
    return s > 1.0 ? 1.0 : s;
}

void ctrl_zero_speed(ctrl_t *c)
{
    c->speed_cmd = 0.0;
}

int ctrl_update(ctrl_t *c, const ctrl_in_t *in, ctrl_out_t *out)
{
    /* Speed error moves the pitch target, within a small range around theta0.
     * Forward speed wanted (positive error) leans the robot forward. */
    /* Oscillation guard: while the pitch is rocking fast, turn the speed loop down so it cannot feed the rocking. */
    double a = fabs(in->pitch_rate);
    if (isfinite(a)) c->osc += (LOOP_MS_DT / (OSC_TAU_S + LOOP_MS_DT)) * (a - c->osc);
    c->kv_scale = 1.0;
    if (c->kv_damp_rate > 0.0) {
        c->kv_scale = 2.0 - c->osc / c->kv_damp_rate;       /* 1 at the rate, 0 at twice the rate */
        if (c->kv_scale > 1.0) c->kv_scale = 1.0;
        if (c->kv_scale < 0.0) c->kv_scale = 0.0;
    }
    double speed_err = c->speed_cmd - in->speed;
    out->pitch_target = c->theta0 + clamp(c->kv * c->kv_scale * speed_err, c->kv_range);
    /* Lab 05 rule: the target stays inside half of the smaller cutoff. */
    double half_cut = 0.5 * (CUT_FWD_DEG < CUT_BACK_DEG ? CUT_FWD_DEG : CUT_BACK_DEG);
    out->pitch_target = clamp(out->pitch_target, half_cut);
    out->error = out->pitch_target - in->pitch;
    out->pid_output = 0.0;
    out->left = 0.0;
    out->right = 0.0;

    /* Safety: a cutoff beyond the limits (or a non-finite pitch) latches the motors off once they are
     * armed. Before arming the motors are already off, so a robot that is tilted or being carried
     * simply stays off until it is held near theta0. */
    int beyond = !isfinite(in->pitch) || in->pitch > CUT_FWD_DEG || in->pitch < -CUT_BACK_DEG;
    if (c->tripped || (c->armed && beyond)) {
        c->tripped = 1;
        c->armed = 0;
        c->integral = 0.0;
        return 0;
    }

    /* Arming: near the balance angle for ARM_HOLD_MS before the motors go live. */
    if (!c->armed) {
        if (fabs(in->pitch - c->theta0) < ARM_BAND_DEG)
            c->in_band_ms++;
        else
            c->in_band_ms = 0;
        if (c->in_band_ms >= ARM_HOLD_MS)
            c->armed = 1;
        c->integral = 0.0;
        return 0;
    }

    /* Block-rest trip: resting against a stop (Lab 05 v2). */
    double hi = c->stop_fwd > c->stop_back ? c->stop_fwd : c->stop_back;
    double lo = c->stop_fwd > c->stop_back ? c->stop_back : c->stop_fwd;
    int near_block = c->stops_valid && c->use_stops && (in->pitch >= hi - NEAR_BLOCK_DEG || in->pitch <= lo + NEAR_BLOCK_DEG);
    if (near_block && fabs(in->pitch_rate) < NEAR_BLOCK_RATE) {
        if (++c->block_rest_ms >= BLOCK_REST_MS) {
            c->tripped = 1;
            c->armed = 0;
            c->integral = 0.0;
            return 0;
        }
    } else {
        c->block_rest_ms = 0;
    }

    /* P, I and D written out. Derivative is on the measurement: de/dt = -pitch_rate
     * (the target moves slowly, so this avoids a kick when the speed command steps). */
    double p = c->kp * out->error;
    c->integral += out->error * LOOP_MS_DT;
    if (c->i_reset > 0.0 && fabs(c->integral) > c->i_reset) {   /* above the ceiling: falling or rocking */
        if (c->i_decay_s > 0.0)
            c->integral -= c->integral * (LOOP_MS_DT / c->i_decay_s) > fabs(c->integral) ? c->integral : c->integral * (LOOP_MS_DT / c->i_decay_s);   /* bleed off slowly */
        else
            c->integral = 0.0;                               /* no decay time: start over */
    }
    if (c->ki > 0.0)
        c->integral = clamp(c->integral, I_LIMIT / c->ki);   /* anti-windup */
    else
        c->integral = 0.0;
    double i = c->ki * c->integral;
    double d = c->kd * (-in->pitch_rate);
    /* Speed feedforward: the motor's back-EMF grows with wheel speed, so a rolling robot needs duty just to keep
     * rolling. Adding a small share of the measured speed (forward positive, same side as forward duty) pays that
     * part directly, instead of the pitch loop leaning and sagging to pay it. Held below KFF_MAX (loop gain stays
     * under 1), used only while driving or when the pitch is off the balance angle, and ignored if the speed reading is not finite. */
    double kff = isfinite(in->speed) ? clamp(c->kff, KFF_MAX) : 0.0;
    if (kff < 0.0) kff = 0.0;
    kff *= ctrl_kff_scale(c->speed_cmd, in->pitch - c->theta0);   /* not while sitting still near the balance angle */
    out->pid_output = DRIVE_SIGN * (p + i + d) + kff * in->speed;

    /* Lab 04 deadband compensation, ramped through zero (can be switched off in the tuning window). */
    double u = out->pid_output;
    if (c->deadband_on)
        u += (fabs(u) >= DEADBAND_RAMP ? (u > 0 ? 1.0 : -1.0) : u / DEADBAND_RAMP) * c->deadband_duty;

    /* Steering strength grows with speed, so the robot veers while moving and does not pivot at a standstill. */
    double usteer = clamp(in->steer, 1.0) * STEER_DUTY * ctrl_steer_scale(c);
    out->left  = clamp(u - usteer, c->max_duty);
    out->right = clamp(u + usteer, c->max_duty);
    return 1;
}
