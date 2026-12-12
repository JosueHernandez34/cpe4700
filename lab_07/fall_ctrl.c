#include <math.h>
#include <string.h>
#include "fall_ctrl.h"

static double clampd(double x, double lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

const char *fall_state_name(int s)
{
    static const char *N[] = { "WAIT_ARM", "BALANCE", "BRAKE", "OFF" };
    return (s >= 0 && s <= FS_OFF) ? N[s] : "?";
}

const char *fall_reason_name(int r)
{
    static const char *N[] = { "-", "ANGLE", "STOP", "SAT", "SPEED", "TRIP", "NO_LIFT", "NO_CATCH", "OVERSHOOT", "NOT_STABLE", "SET_DOWN", "LEAN" };
    return (r >= 0 && r <= FALL_LEAN) ? N[r] : "?";
}

const char *fall_brake_name(int b)
{
    static const char *N[] = { "STOPPED", "TIMEOUT", "SKIPPED" };
    return (b >= 0 && b <= BRAKE_SKIPPED) ? N[b] : "?";
}

void fall_init(fall_t *f)
{
    memset(f, 0, sizeof *f);
    f->fall_deg = FALL_DEG_DEF;
    f->stop_margin = FALL_STOP_MARGIN;
    f->sat_frac = FALL_SAT_FRAC;
    f->sat_ms = FALL_SAT_MS;
    f->run_speed = FALL_RUN_SPEED;
    f->run_ms = FALL_RUN_MS;
    f->brake_on = 1;
    f->k_brake = BRAKE_K;
    f->brake_max = BRAKE_MAX_DUTY;
    f->done_speed = BRAKE_DONE_SPEED;
    f->done_ms = BRAKE_DONE_MS;
    f->brake_max_ms = BRAKE_MAX_MS;
    f->dyn = 0;
    f->max_lean = FALL_MAX_LEAN;
    f->tilt_rate = FALL_TILT_RATE;
    f->tilt_extra = FALL_TILT_EXTRA;
    f->state = FS_WAIT_ARM;
    f->sat_since = f->run_since = f->done_since = -1;
}

void fall_reset(fall_t *f)
{
    f->state = FS_WAIT_ARM;
    f->sat_since = f->run_since = f->done_since = -1;
    f->run_sgn = 0;
    f->brake_duty = 0.0;
}

static void enter(fall_t *f, int s, long t)
{
    f->state = s;
    f->t_state = t;
    f->sat_since = f->run_since = f->done_since = -1;
    f->run_sgn = 0;
}

/* Which fall condition holds this pass (FALL_NONE if none). Timers are updated here. */
static int detect(fall_t *f, const ctrl_t *c, const fall_in_t *in, double duty, double target)
{
    double dev = in->pitch - c->theta0;
    if (f->dyn) {
        if (f->max_lean > 0.0 && fabs(dev) > f->max_lean) return FALL_LEAN;
        double e = in->pitch - target;                     /* from the commanded lean */
        double back = e > 0 ? -in->rate : in->rate;        /* deg/s back toward the target */
        if (fabs(e) > f->fall_deg && (back < f->tilt_rate || fabs(e) > f->fall_deg + f->tilt_extra)) return FALL_ANGLE;
    } else if (fabs(dev) > f->fall_deg) return FALL_ANGLE;

    if (c->stops_valid && c->use_stops) {
        double hi = c->stop_fwd > c->stop_back ? c->stop_fwd : c->stop_back;
        double lo = c->stop_fwd > c->stop_back ? c->stop_back : c->stop_fwd;
        double up = hi - c->theta0, down = c->theta0 - lo;           /* distance from the balance angle to each stop */
        if (up > 0.0 && dev >= fmax(up - f->stop_margin, FALL_STOP_MIN_DEV)) return FALL_STOP;
        if (down > 0.0 && -dev >= fmax(down - f->stop_margin, FALL_STOP_MIN_DEV)) return FALL_STOP;
    }

    if (fabs(duty) >= f->sat_frac * c->max_duty) {
        if (f->sat_since < 0) f->sat_since = in->t_ms;
        if (in->t_ms - f->sat_since >= f->sat_ms) return FALL_SAT;
    } else {
        f->sat_since = -1;
    }

    double sp = f->dyn ? in->speed - c->speed_cmd : in->speed;   /* dynamic: runaway = far off the speed command */
    int sgn = sp > f->run_speed ? 1 : (sp < -f->run_speed ? -1 : 0);
    if (sgn != 0 && sgn == f->run_sgn) {
        if (in->t_ms - f->run_since >= f->run_ms) return FALL_SPEED;
    } else {
        f->run_sgn = sgn;
        f->run_since = in->t_ms;
    }
    return FALL_NONE;
}

static void finish(fall_t *f, const ctrl_t *c, const fall_in_t *in, fall_out_t *out, int how)
{
    (void)c;
    f->rec.brake_end = how;
    f->rec.brake_ms = in->t_ms - f->rec.t_ms;
    f->rec.travel = in->count - f->count0;
    f->rec.pitch_end = in->pitch;
    out->done = 1;
    out->left = out->right = 0.0;
    out->live = 0;
    f->brake_duty = 0.0;
    enter(f, FS_OFF, in->t_ms);
}

/* Velocity control: drive the wheel speed to zero. Returns 1 while the brake is still running. */
static int brake(fall_t *f, const ctrl_t *c, const fall_in_t *in, fall_out_t *out)
{
    double dev = fabs(in->pitch - c->theta0);
    if (dev > f->rec.peak_dev) f->rec.peak_dev = dev;

    if (fabs(in->speed) < f->done_speed) {
        if (f->done_since < 0) f->done_since = in->t_ms;
        if (in->t_ms - f->done_since >= f->done_ms) { finish(f, c, in, out, BRAKE_STOPPED); return 0; }
    } else {
        f->done_since = -1;
    }
    if (in->t_ms - f->t_state >= f->brake_max_ms) { finish(f, c, in, out, BRAKE_TIMEOUT); return 0; }

    double u = clampd(-f->k_brake * in->speed, f->brake_max);
    f->brake_duty = u;
    out->left = out->right = u;
    out->live = 1;
    return 1;
}

/* A fall: record it, clear the controller, and start the brake (or cut the motors) on this very pass. */
static void start_fall(fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out, int why, double duty, double balanced_s)
{
    f->n_falls++;
    memset(&f->rec, 0, sizeof f->rec);
    f->rec.n = f->n_falls;
    f->rec.reason = why;
    f->rec.t_ms = in->t_ms;
    f->rec.pitch = in->pitch;
    f->rec.rate = in->rate;
    f->rec.speed = in->speed;
    f->rec.duty = duty;
    f->rec.peak_dev = fabs(in->pitch - c->theta0);
    f->rec.balanced_s = balanced_s;
    f->count0 = in->count;
    out->fell = 1;
    ctrl_rearm(c);                                  /* integral and speed command cleared; it must be stood up to arm again */
    enter(f, FS_BRAKE, in->t_ms);
    if (!f->brake_on) { finish(f, c, in, out, BRAKE_SKIPPED); return; }
    brake(f, c, in, out);
}

void fall_begin(fall_t *f, long t_ms) { enter(f, FS_BALANCE, t_ms); }

void fall_trigger(fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out, int why)
{
    memset(out, 0, sizeof *out);
    out->co.pitch_target = c->theta0;
    out->co.error = c->theta0 - in->pitch;
    start_fall(f, c, in, out, why, 0.0, 0.0);
}

void fall_step(fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out)
{
    memset(out, 0, sizeof *out);
    out->co.pitch_target = c->theta0;
    out->co.error = c->theta0 - in->pitch;
    f->brake_duty = 0.0;

    /* A failed IMU read: motors off at once, whatever the state. */
    if (!isfinite(in->pitch) || fabs(in->pitch) > FALL_IMU_BAD_DEG) {
        out->imu_bad = 1;
        if (f->state != FS_OFF) enter(f, FS_OFF, in->t_ms);
        return;
    }

    ctrl_in_t ci = { in->pitch, in->rate, in->speed, in->steer };

    switch (f->state) {
    case FS_WAIT_ARM:
    case FS_OFF:
        if (ctrl_update(c, &ci, &out->co)) {           /* armed this pass: the PID output is live from now */
            enter(f, FS_BALANCE, in->t_ms);
            out->left = out->co.left; out->right = out->co.right; out->live = 1;
        } else if (c->tripped) {
            ctrl_rearm(c);                              /* off anyway; just wait to be stood up again */
        }
        return;

    case FS_BALANCE: {
        int live = ctrl_update(c, &ci, &out->co);
        double duty = fabs(out->co.left) > fabs(out->co.right) ? out->co.left : out->co.right;
        int why = !live ? FALL_TRIP : (f->no_detect ? FALL_NONE : detect(f, c, in, duty, out->co.pitch_target));
        if (why == FALL_NONE) {
            out->left = out->co.left; out->right = out->co.right; out->live = 1;
            return;
        }
        start_fall(f, c, in, out, why, live ? duty : 0.0, (in->t_ms - f->t_state) / 1000.0);
        return;
    }

    case FS_BRAKE:
        brake(f, c, in, out);
        return;
    }
}
