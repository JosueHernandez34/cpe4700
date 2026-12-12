#include "reward.h"
#include <math.h>

static double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }

double rw_band(double v_dir)
{
    return RW_BAND0_DEG + RW_BAND_EXTRA_DEG * clampd(v_dir / RW_V_REF, 0.0, 1.0);
}

void rw_add(rw_acc_t *a, double dev, double speed, int dir, double dt, int on_ground)
{
    double v = speed * dir;                       /* + = moving the commanded way */
    double lean = dev * dir;                      /* + = leaning toward the direction of travel */
    double band = rw_band(v);
    double excess = lean > band ? lean - band : (-lean > RW_BAND0_DEG ? -lean - RW_BAND0_DEG : 0.0);
    if (excess > RW_EXC_CAP) excess = RW_EXC_CAP;  /* the same on either side, however far it fell */
    a->pen += excess * excess * dt;
    if (excess == 0.0) {
        a->in_band += dt;
        a->on += clampd(v / RW_V_REF, 0.0, 1.0) * dt;
    }
    if (on_ground) a->ground += dt;
    a->net_edges += v * dt;
    a->abs_edges += fabs(speed) * dt;
    a->secs += dt;
}

double rw_net_rev(const rw_acc_t *a) { return a->net_edges / RW_EDGES_REV; }

double rw_total_stage(const rw_acc_t *a, int hits, int came_up, int cut, int stage)
{
    double s = a->secs > 0.0 ? a->secs : 1.0;
    double rev = rw_net_rev(a), arev = a->abs_edges / RW_EDGES_REV;
    int h = hits > RW_HIT_MAX ? RW_HIT_MAX : hits;
    double r;
    if (stage == 1)      r = (-RW_W_PEN * a->pen + RW_W_ON * a->in_band - RW_W_MOVE * arev) / s - RW_W_HIT * h;
    else if (stage == 2) r = (-0.3 * RW_W_PEN * a->pen + RW_W_ON * a->on + RW_W_DIST * rev) / s - RW_W_HIT2 * h;
    else                 r = (-RW_W_PEN * a->pen + RW_W_ON * a->on + RW_W_DIST * rev) / s - RW_W_HIT * h;
    r -= RW_W_GROUND * a->ground / s;
    if (cut) r -= RW_W_CUT;
    if (!came_up) r -= RW_W_HIT;                  /* never got off the wedge */
    return r;
}

double rw_total(const rw_acc_t *a, int hits, int came_up) { return rw_total_stage(a, hits, came_up, 0, 3); }

int rw_pass(const rw_acc_t *a, int hits, int came_up, int cut, int stage)
{
    double s = a->secs > 0.0 ? a->secs : 1.0;
    if (!came_up || cut) return 0;
    if (stage == 1) return hits == 0 && a->abs_edges / RW_EDGES_REV / s < RW_STILL_REV_S;
    if (stage == 2) return a->ground / s <= RW_GROUND_FRAC_S2 && rw_net_rev(a) / s >= RW_MIN_RATE;
    return hits == 0 && a->ground == 0.0 && rw_net_rev(a) / s >= RW_MIN_RATE;
}

static double urand(rw_es_t *e)
{
    e->rng = e->rng * 1664525u + 1013904223u;
    return ((e->rng >> 8) + 0.5) / 16777216.0;
}
static double gauss(rw_es_t *e)                   /* Box-Muller */
{
    double u1 = urand(e), u2 = urand(e);
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}
static double rnd(double x, double step) { return round(x / step) * step; }

void rw_es_init(rw_es_t *e, rw_gain_t start, int use_wind, unsigned seed)
{
    *e = (rw_es_t){ 0 };
    start.wind = clampd(start.wind > 0.0 ? start.wind : RW_WIND0, RW_WIND_MIN, RW_WIND_MAX);
    e->best = e->cand = start;
    e->use_wind = use_wind;
    e->sigma = RW_ES_SIGMA0;
    e->rng = seed ? seed : 1u;
}

int rw_es_update(rw_es_t *e, double r, int pass)
{
    if (e->done) return 1;
    e->n++;
    if (!e->has_best) { e->best = e->cand; e->best_r = r; e->has_best = 1; }
    else if (r > e->best_r) {
        e->best = e->cand; e->best_r = r;
        e->sigma = fmin(e->sigma * 1.2, RW_ES_SIGMA_MAX);
    } else {
        e->sigma = fmax(e->sigma * 0.85, RW_ES_SIGMA_MIN);
    }
    if (e->n >= RW_ES_MAX) { e->done = 1; e->cand = e->best; return 1; }
    (void)pass;                                   /* a pass does not stop the search: it keeps refining around the best gains */
    rw_gain_t g = e->best;
    g.kp = clampd(rnd(g.kp * exp(e->sigma * gauss(e)), 0.0005), 0.01, 0.2);
    g.kd = clampd(rnd(g.kd + 0.0005 * 8.0 * e->sigma * gauss(e), 0.0005), 0.0, 0.03);   /* additive: Kd is small, a ratio would round back to itself */
    g.kv = clampd(rnd(g.kv * exp(e->sigma * gauss(e)), 0.0001), 0.0005, 0.006);
    if (e->use_wind) g.wind = clampd(rnd(g.wind * exp(e->sigma * gauss(e)), 0.1), RW_WIND_MIN, RW_WIND_MAX);
    e->cand = g;
    return 0;
}
