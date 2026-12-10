#include <math.h>
#include <string.h>
#include "thr_ctrl.h"

static double clamp(double x, double lim)
{
    return x > lim ? lim : (x < -lim ? -lim : x);
}

/* ------------------------------------------------------------------ item 2: speed filter */

void thr_sfilt_reset(thr_sfilt_t *f)
{
    memset(f, 0, sizeof *f);
}

double thr_sfilt_update(thr_sfilt_t *f, double t_s, double raw_speed)
{
    f->t[f->head] = t_s;
    f->v[f->head] = raw_speed;
    f->head = (f->head + 1) % THR_SFILT_N;
    if (f->count < THR_SFILT_N) f->count++;
    if (!f->have) {                                  /* first pass: start from the measurement, not from 0 */
        f->have = 1;
        f->out = raw_speed;
        f->next_t = t_s + THR_SPEED_UPDATE_S;
        return f->out;
    }
    if (t_s >= f->next_t) {
        double sum = 0.0;
        int n = 0;
        for (int k = 0; k < f->count; k++) {
            int i = (f->head - 1 - k + THR_SFILT_N) % THR_SFILT_N;
            if (t_s - f->t[i] >= THR_SPEED_WINDOW_S) break;
            sum += f->v[i];
            n++;
        }
        if (n > 0) f->out = sum / n;
        f->next_t += THR_SPEED_UPDATE_S;
        if (f->next_t <= t_s) f->next_t = t_s + THR_SPEED_UPDATE_S;      /* fell behind: do not catch up in a burst */
    }
    return f->out;
}

/* ------------------------------------------------------------------ item 5: pitch rate */

void thr_rate_reset(thr_rate_t *r)
{
    memset(r, 0, sizeof *r);
}

double thr_rate_update(thr_rate_t *r, double t_s, double pitch_deg)
{
    if (!r->have) {
        r->have = 1;
        r->last_pitch = pitch_deg;
        r->last_t = t_s;
        return r->rate;
    }
    double dt = t_s - r->last_t;
    if (dt <= 0.0) return r->rate;
    /* A new IMU update shows as a changed value. A value that stays the same is also an update once it has stayed
     * that way for THR_RATE_FORCE_S (a robot at rest): the difference is then 0 over the measured time. */
    if (pitch_deg != r->last_pitch || dt >= THR_RATE_FORCE_S) {
        r->raw = (pitch_deg - r->last_pitch) / dt;
        r->rate += ROBOT_RATE_FILTER * (r->raw - r->rate);
        r->last_pitch = pitch_deg;
        r->last_t = t_s;
    }
    return r->rate;
}

/* ------------------------------------------------------------------ items 4, 6, 8, 9: controller */

void thr_x_init(thr_x_t *x)
{
    x->db_pos = DEADBAND_DUTY;
    x->db_neg = DEADBAND_DUTY;
    x->block_speed_eps = THR_BLOCK_SPEED_EPS;
    x->in_band_s = 0.0;
    x->block_rest_s = 0.0;
}

void thr_x_rearm(thr_x_t *x)
{
    x->in_band_s = 0.0;
    x->block_rest_s = 0.0;
}

int thr_ctrl_update(ctrl_t *c, thr_x_t *x, const ctrl_in_t *in, thr_out_t *to, double dt)
{
    ctrl_out_t *out = &to->o;
    to->after_db = 0.0;
    if (!(dt > 0.0) || !isfinite(dt)) dt = LOOP_MS_DT;       /* never integrate a bad time step */

    double speed_err = c->speed_cmd - in->speed;
    out->pitch_target = c->theta0 + clamp(c->kv * speed_err, PITCH_TARGET_RANGE);
    double half_cut = 0.5 * (CUT_FWD_DEG < CUT_BACK_DEG ? CUT_FWD_DEG : CUT_BACK_DEG);
    out->pitch_target = clamp(out->pitch_target, half_cut);
    out->error = out->pitch_target - in->pitch;
    out->pid_output = 0.0;
    out->left = 0.0;
    out->right = 0.0;

    int beyond = !isfinite(in->pitch) || in->pitch > CUT_FWD_DEG || in->pitch < -CUT_BACK_DEG;
    if (c->tripped || (c->armed && beyond)) {
        c->tripped = 1;
        c->armed = 0;
        c->integral = 0.0;
        return 0;
    }

    if (!c->armed) {
        if (fabs(in->pitch - c->theta0) < ARM_BAND_DEG)
            x->in_band_s += dt;
        else
            x->in_band_s = 0.0;
        c->in_band_ms = (int)(x->in_band_s * 1000.0);
        if (c->in_band_ms >= ARM_HOLD_MS)
            c->armed = 1;
        c->integral = 0.0;
        return 0;
    }

    /* Item 8: the block-rest timer counts only while the wheels are (nearly) stopped. A robot that rocks against a stop
     * while the wheels still turn is not "resting". */
    double hi = c->stop_fwd > c->stop_back ? c->stop_fwd : c->stop_back;
    double lo = c->stop_fwd > c->stop_back ? c->stop_back : c->stop_fwd;
    int near_block = c->stops_valid && (in->pitch >= hi - NEAR_BLOCK_DEG || in->pitch <= lo + NEAR_BLOCK_DEG);
    if (near_block && fabs(in->pitch_rate) < NEAR_BLOCK_RATE && fabs(in->speed) < x->block_speed_eps) {
        x->block_rest_s += dt;
        c->block_rest_ms = (int)(x->block_rest_s * 1000.0);
        if (c->block_rest_ms >= BLOCK_REST_MS) {
            c->tripped = 1;
            c->armed = 0;
            c->integral = 0.0;
            return 0;
        }
    } else {
        x->block_rest_s = 0.0;
        c->block_rest_ms = 0;
    }

    /* Item 4: the integral uses the measured pass time. */
    double p = c->kp * out->error;
    c->integral += out->error * dt;
    if (c->ki > 0.0)
        c->integral = clamp(c->integral, I_LIMIT / c->ki);
    else
        c->integral = 0.0;
    double i = c->ki * c->integral;
    double d = c->kd * (-in->pitch_rate);
    out->pid_output = DRIVE_SIGN * (p + i + d);

    /* Item 6: deadband compensation, ramped through zero, with an offset per direction. */
    double u = out->pid_output;
    if (c->deadband_on) {
        double off = u > 0.0 ? x->db_pos : x->db_neg;
        u += (fabs(u) >= DEADBAND_RAMP ? (u > 0 ? 1.0 : -1.0) : u / DEADBAND_RAMP) * off;
    }
    to->after_db = u;

    double usteer = clamp(in->steer, 1.0) * STEER_DUTY * ctrl_steer_scale(c);
    out->left  = clamp(u - usteer, MAX_DUTY);
    out->right = clamp(u + usteer, MAX_DUTY);
    return 1;
}
