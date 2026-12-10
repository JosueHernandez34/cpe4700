#include <math.h>
#include <string.h>
#include "recover_ctrl.h"

static double clampd(double x, double lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

const char *recover_phase_name(int p)
{
    static const char *N[] = { "WAIT", "COUNTDOWN", "PICKUP", "CATCH", "SETTLE", "DRIVE", "HOLD", "BRAKING", "DONE", "PARKED", "SET_DOWN", "STOPPING" };
    return (p >= 0 && p <= RP_STOP) ? N[p] : "?";
}

void recover_init(recover_t *r)
{
    memset(r, 0, sizeof *r);
    r->kb = REC_KB; r->kick_min = REC_KICK_MIN; r->burst_max = REC_BURST_MAX; r->burst_ms = REC_BURST_MS;
    r->accel = REC_ACCEL; r->lead = REC_LEAD_DEG;
    r->kd_catch = REC_KD_CATCH; r->catch_band = REC_CATCH_BAND; r->catch_rate = REC_CATCH_RATE;
    r->catch_ms = REC_CATCH_MS; r->ramp_ms = REC_RAMP_MS; r->over_deg = REC_OVER_DEG;
    r->stable_band = REC_STABLE_BAND; r->stable_speed = REC_STABLE_SPEED; r->stable_ms = REC_STABLE_MS; r->settle_ms = REC_SETTLE_MS;
    r->drive_speed = REC_DRIVE_SPEED; r->drive_ms = (int)(REC_DRIVE_S * 1000); r->hold_ms = REC_HOLD_MS;
    r->still_ms = REC_STILL_MS; r->countdown_ms = REC_COUNTDOWN_MS; r->still_rate = REC_STILL_RATE; r->min_dev = REC_MIN_DEV_DEG;
    r->setdown_deg = REC_SETDOWN_DEG; r->setdown_rate = REC_SETDOWN_RATE; r->setdown_ms = REC_SETDOWN_MS;
    r->retries = REC_RETRIES;
    r->back = recover_pick(r, 1);
    r->back.accel = REC_ACCEL_BACK;
    recover_reset(r);
}

void recover_reset(recover_t *r)
{
    r->state = RS_WAIT;
    r->phase = RP_WAIT;
    r->side = 0;
    r->rest_pitch = 0.0;
    r->t_state = r->t_still = r->t_catch_end = r->t_phase0 = r->t_ok = -1;
    r->run_sub = RP_SETTLE;
    r->peak_rate = 0.0;
    r->reach = -1e9;
    r->burst_ms_used = 0;
    r->finished = 0;
    r->outcome = RO_NONE;
    r->handover_set = 0;
    r->ho_rate = r->ho_dist = r->ho_speed = 0.0;
    r->pickup_req = r->setdown_req = 0;
    r->sd_side = 0;
    r->refused = 0;
    r->auto_pending = 0;
    r->lifting = 0;
}

/* Drive mode: back to PARKED after a brake, keeping the settings and the counts. */
static void park(recover_t *r, long t)
{
    int np = r->n_pickups, ng = r->n_good, tl = r->tries_left, nr = r->n_retries;
    recover_reset(r);
    r->n_pickups = np; r->n_good = ng; r->tries_left = tl; r->n_retries = nr;
    r->t_state = t;
}

/* A brake has just finished. A failure the user did not ask for uses one retry while any are left: back to WAIT (Wedge
 * recover) or PARKED with an automatic pickup pending (drive mode). Drive mode always parks. Returns 1 if it went back. */
static int after_brake(recover_t *r, const fall_t *f, long t)
{
    if (r->cal) {
        /* Calibration: after a set-down (or any landing after a drive) the next cycle starts by itself. A get-up that
         * fails before driving uses a retry; with none left the calibration ends. */
        if (r->cal_drove && !r->cal_judged && (r->run_sub == RP_DRIVE || r->run_sub == RP_STOP || r->run_sub == RP_SETTLE)) {   /* the drive (or its slow-down and stop) was cut short: judge it as touched */
            r->cal_st.cut = 1;
            if (r->cal_st.hits == 0) { r->cal_st.hits = 1; r->cal_st.hit_fwd += r->cal_dir > 0; r->cal_st.hit_back += r->cal_dir < 0; }
            r->cal_ready = 1; r->cal_judged = 1;
        }
        int ok = f->rec.reason == FALL_USER || r->cal_drove;
        int retry = !ok;
        if (ok) r->tries_left = r->retries;
        else if (r->tries_left > 0) { r->tries_left--; r->n_retries++; }
        else { park(r, t); r->cal_cancel = 1; r->auto_pending = 0; r->retried = 0; return 1; }   /* retries used up: wait parked, A resumes (the run is not ended) */
        park(r, t);
        r->catch_arm = (f->rec.reason != FALL_USER);
        r->auto_pending = !r->cal_cancel;
        r->retried = retry;
        return 1;
    }
    int retry = r->tries_left > 0 && f->rec.reason != FALL_USER;
    if (!r->cont && !retry) return 0;
    if (retry) { r->tries_left--; r->n_retries++; }
    park(r, t);
    r->auto_pending = r->cont && retry;
    r->retried = retry;
    return 1;
}

rec_pick_t recover_pick(const recover_t *r, int side)
{
    if (side < 0) return r->back;
    return (rec_pick_t){ r->kick_min, r->kb, r->accel, r->lead, r->kd_catch };
}

int recover_phase(const recover_t *r, const fall_t *f)
{
    if (r->finished) return r->outcome == RO_SUCCESS ? RP_DONE : RP_BRAKING;
    if (r->state == RS_RUN && f->state != FS_BALANCE) return RP_BRAKING;
    switch (r->state) {
    case RS_WAIT: return r->cont ? RP_PARKED : RP_WAIT;
    case RS_SETDOWN: return RP_SETDOWN;
    case RS_COUNTDOWN: return RP_COUNTDOWN;
    case RS_PICKUP: return RP_PICKUP;
    case RS_CATCH: return RP_CATCH;
    default: return r->run_sub;
    }
}

int recover_balancing(const recover_t *r, const fall_t *f)
{
    return !r->finished && r->state == RS_RUN && f->state == FS_BALANCE;
}

static void enter(recover_t *r, int s, long t)
{
    r->state = s;
    r->t_state = t;
    r->t_ok = -1;
}

/* A failure: the wheels are braked to zero speed (fall_ctrl), then the motors go off. */
static void fail(recover_t *r, fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out, int why)
{
    fall_trigger(f, c, in, out, why);
    r->outcome = RO_FAILED;
    enter(r, RS_RUN, in->t_ms);          /* fall_step finishes the brake from the next pass on */
}

static void start_setdown(recover_t *r, ctrl_t *c, int side, long t)
{
    r->sd_side = side;
    c->integral = 0.0;
    enter(r, RS_SETDOWN, t);
}

static double round_step(double x) { return round(x / CAL_GAIN_STEP) * CAL_GAIN_STEP; }

const char *cal_result_name(int res)
{
    static const char *N[] = { "CLEAN", "SAGGED (Kp up)", "OSCILLATED (Kp down, Kd up)", "done (values kept)", "LEARN (reward)" };
    return (res >= 0 && res <= CAL_LEARN) ? N[res] : "?";
}

int cal_evaluate(cal_dir_t *d, gainset_t *g, const cal_stats_t *s)
{
    d->cycles++;
    if (d->done) return CAL_FROZEN;
    if (s->hits == 0) {
        if (++d->clean >= CAL_CLEAN_NEEDED) d->done = 1;
        return CAL_CLEAN;
    }
    d->clean = 0;
    double hz = s->secs > 0.0 ? s->cross / (2.0 * s->secs) : 0.0;
    if (hz > CAL_OSC_HZ) {
        g->kp = round_step(g->kp * (1.0 - CAL_KP_FRAC));
        g->kd = round_step(g->kd + CAL_KD_STEP);
        if (g->kp < 0.005) g->kp = 0.005;
        if (g->kd > 0.03) g->kd = 0.03;
        return CAL_OSC;
    }
    double up = round_step(g->kp * (1.0 + CAL_KP_FRAC));
    g->kp = up > g->kp ? up : g->kp + CAL_GAIN_STEP;
    if (g->kp > 0.2) g->kp = 0.2;
    return CAL_SAG;
}

/* Calibration speed command scale: 0 in stage 1 (stand still), else 1 with a linear ramp to 0 over the last wind_s of the drive. */
static double cal_speed_scale(const recover_t *r, long t)
{
    if (r->cal_stage == 1) return 0.0;
    double w = r->wind_s[r->cal_dir > 0] * 1000.0;
    double cap = 0.8 * r->drive_ms;
    if (w > cap) w = cap;
    double left = r->drive_ms - (t - r->t_phase0);
    if (w <= 0.0 || left >= w) return 1.0;
    return left > 0.0 ? left / w : 0.0;
}

static void cal_add(cal_stats_t *s, double dev, double err, double max_lean, double speed, int dir)
{
    double lim = max_lean > 0.0 ? max_lean : FALL_MAX_LEAN;
    if (!s->up && fabs(dev) < lim - 0.5) s->up = 1;    /* it starts ON the wedge: that is not a touch */
    if (!s->up) { s->secs += LOOP_MS_DT; return; }
    if (fabs(dev) >= lim) {
        if (!s->in_hit) { s->hits++; if (dev > 0) s->hit_fwd++; else s->hit_back++; }
        s->in_hit = 1;
    } else if (fabs(dev) < lim - 0.5) {
        s->in_hit = 0;
    }
    if (fabs(dev) > s->peak_dev) s->peak_dev = fabs(dev);
    int sg = err > CAL_CROSS_DEG ? 1 : (err < -CAL_CROSS_DEG ? -1 : 0);
    if (sg && s->sgn && sg != s->sgn) s->cross++;
    if (sg) s->sgn = sg;
    s->err_sum += err; s->n++;
    rw_add(&s->rw, dev, speed, dir, LOOP_MS_DT, fabs(dev) >= lim);
    s->secs += LOOP_MS_DT;
}

/* One catch pass: the balance PID with heavy damping, and no speed loop. */
static int catch_pid(ctrl_t *c, const fall_in_t *in, fall_out_t *out, double kd, double kv)
{
    double kd0 = c->kd, kv0 = c->kv;
    c->kd = kd; c->kv = kv;
    c->armed = 1; c->tripped = 0; c->block_rest_ms = 0;
    ctrl_in_t ci = { in->pitch, in->rate, in->speed, in->steer };
    int live = ctrl_update(c, &ci, &out->co);
    c->kd = kd0; c->kv = kv0;
    if (live) { out->left = out->co.left; out->right = out->co.right; out->live = 1; }
    return live;
}

void recover_step(recover_t *r, fall_t *f, ctrl_t *c, const fall_in_t *in, fall_out_t *out)
{
    long t = in->t_ms;
    double dev = in->pitch - c->theta0;
    int pickup_req = r->pickup_req, setdown_req = r->setdown_req;
    r->pickup_req = r->setdown_req = 0;
    r->retried = 0;
    if (!r->cont) pickup_req = setdown_req = 0;
    if (setdown_req) { r->tries_left = 0; r->auto_pending = 0; if (r->cal) r->cal_cancel = 1; }   /* B: no automatic get-up after this */

    /* Drive mode, B while balancing: lean onto the nearest wedge. B during a pickup or catch: abort (brake, park). */
    if (setdown_req && isfinite(in->pitch) && fabs(in->pitch) <= FALL_IMU_BAD_DEG) {
        if (r->state == RS_RUN && f->state == FS_BALANCE && !r->finished) {
            r->sd_side = fabs(dev) > 0.3 ? (dev > 0 ? 1 : -1) : (in->speed > 0 ? 1 : -1);   /* the side it leans (or rolls) toward */
            c->integral = 0.0;
            enter(r, RS_SETDOWN, t);
        } else if (r->state == RS_PICKUP || r->state == RS_CATCH) {
            memset(out, 0, sizeof *out);
            fail(r, f, c, in, out, FALL_USER);
            return;
        }
    }

    /* A bad IMU value ends everything at once (fall_step handles it). */
    if (r->state == RS_RUN || !isfinite(in->pitch) || fabs(in->pitch) > FALL_IMU_BAD_DEG) {
        if (r->state != RS_RUN && !r->finished) { r->state = RS_RUN; r->outcome = RO_FAILED; }
        goto run;
    }

    memset(out, 0, sizeof *out);
    out->co.pitch_target = c->theta0;
    out->co.error = c->theta0 - in->pitch;

    switch (r->state) {
    case RS_WAIT:
        if (r->cont) {
            /* PARKED. A on a wedge: get up now. Held upright: arm the normal way and drive. */
            if (c->tripped) ctrl_rearm(c);
            if (r->cal && r->catch_arm && fabs(dev) < REC_CATCH_NEAR_DEG) { r->catch_arm = 0; r->caught = 1; r->caught_dev = dev; }
            if (r->cal && r->cal_stop) { r->finished = 1; r->outcome = RO_SUCCESS; return; }   /* calibration complete */
            if (r->cal && pickup_req) { r->cal_cancel = 0; r->tries_left = r->retries; }       /* A resumes it */
            if (r->cal && r->direct && fabs(dev) >= r->min_dev && r->cal_done[dev < 0 ? 1 : 0] && (pickup_req || r->auto_pending)) {
                r->auto_pending = 0; pickup_req = 0; r->blocked_done = 1;   /* the only drive from this wedge is already finished */
            }
            if (r->direct && r->auto_pending && !pickup_req) {   /* still on a wedge for a moment, then drive off it */
                if (fabs(dev) >= r->min_dev && fabs(in->rate) < r->still_rate) {
                    if (r->t_still < 0) r->t_still = t;
                    if (t - r->t_still >= REC_RETRY_STILL_MS) { pickup_req = 1; r->t_still = -1; }
                } else {
                    r->t_still = -1;
                }
            }
            if (r->direct && pickup_req) {
                if (fabs(dev) >= r->min_dev && fabs(in->rate) < 3.0 * r->still_rate) {
                    /* No burst: the balance PID goes live on the wedge (calibration: speed command AWAY from it;
                     * Hold + drive: the sticks). */
                    r->side = dev < 0 ? -1 : 1;
                    r->last_side = r->side;
                    r->rest_pitch = in->pitch;
                    r->outcome = RO_NONE; r->refused = 0; r->auto_pending = 0; r->catch_arm = 0;
                    r->n_pickups++;
                    c->armed = 1; c->tripped = 0; c->integral = 0.0; c->in_band_ms = 0; c->block_rest_ms = 0; c->speed_cmd = 0.0;
                    fall_begin(f, t);
                    r->state = RS_RUN; r->run_sub = r->cal ? RP_SETTLE : RP_DRIVE; r->t_phase0 = t; r->t_ok = -1;
                    r->t_catch_end = t - r->ramp_ms;          /* normal gains at once (no catch) */
                    if (r->cal) {
                        /* Calibration: get up and STABILIZE first (speed command 0, the recover gains), then take off. The drive time
                         * and the drive's score start at takeoff. Stage 1 is the get-up itself, so it is scored from here on. */
                        r->cal_dir = r->side < 0 ? 1 : -1;
                        memset(&r->cal_st, 0, sizeof r->cal_st);
                        r->lifting = 1;                       /* no fall until it is up off the wedge (or REC_LIFT_MS) */
                        r->cal_judged = 0;
                        r->cal_drove = (r->cal_stage == 1);   /* stages 2 and 3: a get-up that fails is retried, not judged as a drive */
                    } else {
                        r->lifting = 1;                       /* no fall until it is up off the wedge (or REC_LIFT_MS) */
                        r->cal_drove = 0;
                    }
                    return;                                   /* motors go live from the next pass */
                }
                r->refused = 1;
            }
            if (!r->direct && r->auto_pending && !pickup_req) {   /* automatic retry: still on a wedge for a moment, then up */
                if (fabs(dev) >= r->min_dev && fabs(in->rate) < r->still_rate) {
                    if (r->t_still < 0) r->t_still = t;
                    if (t - r->t_still >= REC_RETRY_STILL_MS) { pickup_req = 1; r->t_still = -1; }
                } else {
                    r->t_still = -1;
                }
            }
            if (pickup_req && !r->direct) {
                if (fabs(dev) >= r->min_dev && fabs(in->rate) < 3.0 * r->still_rate) {
                    r->side = dev < 0 ? -1 : 1;
                    r->rest_pitch = in->pitch;
                    r->peak_rate = 0.0; r->reach = -1e9; r->handover_set = 0; r->refused = 0;
                    r->outcome = RO_NONE;
                    r->auto_pending = 0;
                    r->n_pickups++;
                    r->last_side = r->side;
                    r->cal_drove = 0;
                    enter(r, RS_PICKUP, t);
                    goto pickup_now;
                }
                r->refused = 1;
            }
            if (r->cal) return;                               /* calibration starts only from a wedge: never arms upright */
            ctrl_in_t ci = { in->pitch, in->rate, in->speed, 0.0 };
            if (ctrl_update(c, &ci, &out->co)) {
                c->speed_cmd = 0.0;
                fall_begin(f, t);
                r->state = RS_RUN; r->run_sub = RP_DRIVE; r->t_phase0 = t; r->t_ok = -1;
                r->t_catch_end = t - r->ramp_ms;          /* no catch: the normal gains at once */
                out->left = out->co.left; out->right = out->co.right; out->live = 1;
            }
            return;
        }
        {
        int on_wedge = fabs(dev) >= r->min_dev && fabs(in->rate) < r->still_rate;
        int side = dev < 0 ? -1 : 1;
        if (on_wedge && (r->t_still < 0 || side == r->side)) {
            if (r->t_still < 0) r->t_still = t;
            r->side = side;
            if (t - r->t_still >= r->still_ms) {
                r->rest_pitch = in->pitch;
                r->t_still = -1;
                enter(r, RS_COUNTDOWN, t);
            }
        } else {
            r->t_still = on_wedge ? t : -1;
            r->side = on_wedge ? side : 0;
        }
        return;
        }

    case RS_COUNTDOWN:
        if (fabs(in->pitch - r->rest_pitch) > 1.5 || fabs(in->rate) > 3.0 * r->still_rate) {    /* picked up or moved: start over */
            r->side = 0; r->t_still = -1;
            enter(r, RS_WAIT, t);
            return;
        }
        if (t - r->t_state >= r->countdown_ms) {
            r->peak_rate = 0.0; r->reach = -1e9;
            r->last_side = r->side;
            enter(r, RS_PICKUP, t);
        }
        return;

    case RS_PICKUP:
    pickup_now: {
        rec_pick_t pk = recover_pick(r, r->side);
        double u = -r->side;                                  /* the way toward balance: back wedge +1 (pitch must rise) */
        double dist = u * (c->theta0 - in->pitch);            /* degrees still to go, positive on the wedge side */
        double rate_to = u * in->rate;                        /* deg/s toward balance */
        if (rate_to > r->peak_rate) r->peak_rate = rate_to;
        double dist_pred = rate_to > 0.0 ? dist - rate_to * rate_to / (2.0 * pk.accel) : dist;
        if ((rate_to > r->still_rate && dist_pred <= pk.lead) || dist <= 0.5) {
            r->handover_set = 1; r->ho_rate = rate_to; r->ho_dist = dist; r->ho_speed = in->speed;
            r->burst_ms_used = t - r->t_state;
            c->integral = 0.0;
            enter(r, RS_CATCH, t);
            goto catch_now;
        }
        if (t - r->t_state >= r->burst_ms) { fail(r, f, c, in, out, FALL_NOLIFT); return; }
        double mag = fmax(pk.kb * dist, pk.kick_min);
        double lim = fmin(r->burst_max, c->max_duty);
        double duty = r->side * (mag > lim ? lim : mag);      /* back wedge (side -1): negative duty, wheels back */
        out->left = out->right = duty;
        out->live = 1;
        return;
    }

    case RS_CATCH:
    catch_now: {
        double u = -r->side;
        double past = u * (in->pitch - c->theta0);            /* degrees past balance, positive once beyond it */
        if (past > r->reach) r->reach = past;
        if (past > r->over_deg) { fail(r, f, c, in, out, FALL_OVER); return; }
        if (t - r->t_state >= r->catch_ms) { fail(r, f, c, in, out, FALL_NOCATCH); return; }
        if (!catch_pid(c, in, out, recover_pick(r, r->side).kd_catch, 0.0)) { fail(r, f, c, in, out, FALL_TRIP); return; }
        if (fabs(dev) < r->catch_band && fabs(in->rate) < r->catch_rate) {
            if (r->t_ok < 0) r->t_ok = t;
            if (t - r->t_ok >= REC_CATCH_HOLD_MS) {
                r->t_catch_end = t;
                r->run_sub = RP_SETTLE; r->t_phase0 = t; r->t_ok = -1;
                c->speed_cmd = 0.0;
                fall_begin(f, t);                             /* the fall guard takes over from the next pass */
                r->state = RS_RUN;
            }
        } else {
            r->t_ok = -1;
        }
        return;
    }

    case RS_SETDOWN: {
        /* Balance PID around a balance angle that leans more and more toward the wedge; no speed loop, speed command 0. */
        double lean = (r->cal ? REC_CAL_SETDOWN_RATE : r->setdown_rate) * (t - r->t_state) / 1000.0;
        if (lean > r->setdown_deg + 1.0) lean = r->setdown_deg + 1.0;
        double past = r->sd_side * dev;                       /* deg from theta0 toward the chosen wedge */
        if (past >= r->setdown_deg || t - r->t_state >= (r->cal ? REC_CAL_SETDOWN_MS : r->setdown_ms)) {
            fail(r, f, c, in, out, FALL_USER);                /* let go: brake the wheels, motors off, it tips onto the wedge */
            return;
        }
        if (-past > f->fall_deg) { fail(r, f, c, in, out, FALL_ANGLE); return; }   /* going over the wrong way */
        double th0 = c->theta0, kv0 = c->kv;
        c->theta0 = th0 + r->sd_side * lean; c->kv = 0.0; c->speed_cmd = 0.0;
        ctrl_in_t ci = { in->pitch, in->rate, in->speed, 0.0 };
        int live = ctrl_update(c, &ci, &out->co);
        c->theta0 = th0; c->kv = kv0;
        if (!live) { fail(r, f, c, in, out, FALL_TRIP); return; }
        out->left = out->co.left; out->right = out->co.right; out->live = 1;
        return;
    }
    }
    return;

run:
    /* From the catch on: fall guard + the normal PID, with Kd and Kv ramping in, and the speed command per phase. */
    if (f->state == FS_BALANCE && !r->finished) {
        long since = t - r->t_catch_end;
        double k = r->ramp_ms > 0 ? (since >= r->ramp_ms ? 1.0 : (since < 0 ? 0.0 : (double)since / r->ramp_ms)) : 1.0;
        double target = 0.0;
        if (r->run_sub == RP_DRIVE)
            target = r->cal ? r->cal_dir * r->drive_speed * cal_speed_scale(r, t) : (r->cont ? r->user_speed : -r->side * r->drive_speed);   /* the sticks, or AWAY from the wedge it started on */
        double step = SPEED_SLEW * LOOP_MS_DT;
        c->speed_cmd += clampd(clampd(target, SPEED_MAX) - c->speed_cmd, step);

        int settled = fabs(dev) < r->stable_band && fabs(in->speed) < r->stable_speed;
        if (r->run_sub == RP_SETTLE) {
            if (settled) { if (r->t_ok < 0) r->t_ok = t; } else r->t_ok = -1;
            if (r->cal && r->cal_stage == 1)                  /* stage 1 is scored from the get-up on */
                cal_add(&r->cal_st, dev, in->pitch - (c->theta0 + clampd(c->kv * (c->speed_cmd - in->speed), c->kv_range)), f->max_lean, in->speed, r->cal_dir);
            if ((r->t_ok >= 0 && t - r->t_ok >= r->stable_ms) || (r->cont && !r->cal && t - r->t_phase0 >= REC_CONT_SETTLE_MS)) {
                r->run_sub = RP_DRIVE; r->t_phase0 = t;      /* takeoff: the drive time starts here */
                if (r->cont) r->n_good++;
                if (r->cal) {                                 /* a calibration drive starts: away from the wedge it got up from */
                    r->cal_dir = r->side < 0 ? 1 : -1;
                    r->cal_judged = 0;
                    if (r->cal_stage != 1) memset(&r->cal_st, 0, sizeof r->cal_st);   /* the get-up and settling are not part of the drive */
                    r->cal_drove = 1;
                }
            } else if (t - r->t_phase0 >= r->settle_ms) {
                fall_in_t fi = *in;
                fail(r, f, c, &fi, out, FALL_NOSTABLE);
                return;
            }
        } else if (r->run_sub == RP_DRIVE) {
            if (r->cal) {
                cal_add(&r->cal_st, dev, in->pitch - (c->theta0 + clampd(c->kv * (c->speed_cmd - in->speed), c->kv_range)), f->max_lean, in->speed, r->cal_dir);
                if (t - r->t_phase0 >= (r->cal_stage == 1 ? REC_CAL_HOLD_MS : r->drive_ms)) {   /* the threshold check is made now, at the end of the drive (stage 1: a short hold) */
                    if (!r->cal_st.up && r->cal_st.hits == 0) r->cal_st.hits = 1;   /* never came up off the wedge: too weak */
                    r->run_sub = RP_STOP; r->t_phase0 = t; r->t_ok = -1;
                }
            } else if (!r->cont && t - r->t_phase0 >= r->drive_ms) { r->run_sub = RP_HOLD; r->t_phase0 = t; }
        } else if (r->run_sub == RP_STOP) {
            if (r->cal) cal_add(&r->cal_st, dev, in->pitch - (c->theta0 + clampd(c->kv * (c->speed_cmd - in->speed), c->kv_range)), f->max_lean, in->speed, r->cal_dir);   /* the stop is scored too */
            if (fabs(in->speed) < REC_CAL_STOP_SPEED) { if (r->t_ok < 0) r->t_ok = t; } else r->t_ok = -1;
            if ((r->t_ok >= 0 && t - r->t_ok >= REC_CAL_STOP_MS) || t - r->t_phase0 >= REC_CAL_STOP_MAX_MS) {
                if (r->cal) { r->cal_ready = 1; r->cal_judged = 1; }   /* the drive and its stop are done: judge it (once) */
                start_setdown(r, c, r->cal_dir, t);           /* slowly onto the wedge it was driving toward */
                c->speed_cmd = 0.0;
            }
        } else if (r->run_sub == RP_HOLD) {
            if (t - r->t_phase0 >= r->hold_ms) {
                memset(out, 0, sizeof *out);
                out->co.pitch_target = c->theta0;
                out->co.error = c->theta0 - in->pitch;
                r->finished = 1; r->outcome = RO_SUCCESS;
                c->speed_cmd = 0.0;
                return;                                       /* motors off: success */
            }
        }
        if (r->lifting) {                                     /* Hold + drive, no burst: driving up off the wedge */
            double lim = (f->max_lean > 0.0 ? f->max_lean : FALL_MAX_LEAN) - 0.5;
            if (fabs(dev) < lim) { r->lifting = 0; r->n_good++; }
            else if (t - r->t_phase0 >= REC_LIFT_MS) { r->lifting = 0; fail(r, f, c, in, out, FALL_NOLIFT); return; }
        }
        if (r->cal) f->no_detect = (r->run_sub == RP_DRIVE) || r->lifting;   /* falls ignored during the calibration drive and while it is still coming up off the wedge */
        else if (r->lifting) f->no_detect = 1;
        double kd0 = c->kd, kv0 = c->kv;
        double kdc = recover_pick(r, r->side).kd_catch;
        c->kd = kdc + (kd0 - kdc) * k;
        c->kv = kv0 * k;
        fall_in_t fi = *in;
        fall_step(f, c, &fi, out);
        c->kd = kd0; c->kv = kv0;
    } else if (!r->finished) {
        fall_in_t fi = *in;
        fall_step(f, c, &fi, out);                            /* braking after a fall / failure */
        if (out->done || (r->cont && (f->state == FS_OFF || f->state == FS_WAIT_ARM))) {
            if (!after_brake(r, f, t)) r->outcome = RO_FAILED;   /* no retry left (Wedge recover): the attempt is over */
            return;
        }
    } else {
        memset(out, 0, sizeof *out);
        out->co.pitch_target = c->theta0;
        out->co.error = c->theta0 - in->pitch;
    }
    if (f->state == FS_BRAKE || out->done) r->outcome = RO_FAILED;
    if (out->done) after_brake(r, f, t);
}
