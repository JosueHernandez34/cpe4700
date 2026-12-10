#ifndef REWARD_H
#define REWARD_H
/* Staged reward for Drive calibrate (12/7). One number per drive, higher is better, plus a yes/no PASS per stage.
 *
 * Stages (each is tuned until it passes CAL_PASS_NEEDED drives in a row on the same gains, in both directions):
 *   1  GET UP AND STABILIZE   speed command 0. Pass: came up off the wedge, never cut short, never touched the lean limit
 *                             after coming up, and the wheels stayed nearly still. Tunes the STANDSTILL Kp/Kd/Kv.
 *   2  DRIVE THE RIGHT WAY, NO TIPPING   drives away from the wedge. Pass: never cut short (no fall or runaway, including
 *                             the slow-down at the end), on the ground at most 25 % of the time, net distance in the
 *                             commanded direction. Tunes the DRIVING Kp/Kd/Kv and the slow-down time.
 *   3  DRIVE WITHOUT TOUCHING  same drive; pass needs zero touches of the lean limit and zero time on the ground.
 *
 * Fairness between directions (12/7, Josue): it tips less far forward than backward (the wedges sit at different angles),
 * so nothing here depends on how FAR it fell. The lean past the band is capped (RW_EXC_CAP), time on the ground is counted
 * in seconds, a touch costs the same on either side, and the pass tests are the same yes/no for both directions. Each
 * direction also has its own learner and is only compared with its own earlier drives.
 *
 * The slow-down (wind_s): the speed command ramps to 0 over the last wind_s seconds of the drive, then the stop phase is
 * scored too. wind_s is learned with Kp, Kd and Kv in stages 2 and 3.
 *
 * Learner (rw_es_*): a (1+1) evolution strategy per direction. The best gains so far are perturbed (log-normal, step
 * sigma), one candidate per drive. A drive that PASSES keeps the same gains for the next drive (so passes in a row are on
 * identical gains). A fail tries a new candidate around the best. It gives up after RW_ES_MAX drives and keeps the best. */

#define RW_BAND0_DEG       1.0
#define RW_BAND_EXTRA_DEG  2.0
#define RW_V_REF           300.0   /* edges/s */
#define RW_EDGES_REV       700.0
#define RW_EXC_CAP         2.0     /* deg: lean past the band counts at most this much (no more for falling further) */
#define RW_W_PEN           1.0     /* per deg^2 past the band */
#define RW_W_ON            1.0     /* in the band (stage 3, 2: also moving) */
#define RW_W_MOVE          0.5     /* stage 1: per wheel revolution of travel */
#define RW_W_DIST          1.0     /* per wheel revolution of net distance per second */
#define RW_W_HIT           5.0     /* stage 3: per touch of the hard limit (at most RW_HIT_MAX counted) */
#define RW_W_HIT2          1.0     /* stage 2 */
#define RW_HIT_MAX         4
#define RW_W_GROUND        20.0    /* times the fraction of the drive spent at or past the lean limit */
#define RW_W_CUT           15.0    /* the drive was cut short (fall, runaway), including during the slow-down */
#define RW_MIN_RATE        0.15    /* rev/s of net distance the commanded way for stages 2 and 3 to pass */
#define RW_STILL_REV_S     0.6     /* rev/s of total wheel travel allowed in stage 1 */
#define RW_GROUND_FRAC_S2  0.25    /* stage 2: share of the drive allowed on the ground */
#define RW_WIND_MIN        0.3
#define RW_WIND_MAX        4.0
#define RW_WIND0           1.0

#define RW_PASS_NEEDED     3       /* passes in a row (each on slightly different gains) */
#define RW_REFINE_MIN      8       /* drives of refining before a stage may finish, even if it already passes */
#define RW_ES_MAX          20      /* drives per direction per stage before giving up */
#define RW_ES_SIGMA0       0.25
#define RW_ES_SIGMA_MIN    0.02
#define RW_ES_SIGMA_MAX    0.5

typedef struct { double pen, on, in_band, abs_edges, net_edges, ground, secs; } rw_acc_t;
typedef struct { double kp, kd, kv, wind; } rw_gain_t;
typedef struct {
    rw_gain_t best, cand;
    double best_r, sigma;
    int    n, has_best, done, use_wind;
    unsigned rng;
} rw_es_t;

double rw_band(double v_dir);                                                  /* allowed lean toward travel, deg */
/* dev = pitch - theta0 (deg), speed = signed wheel speed (edges/s), dir = +1/-1 commanded direction, dt in s,
 * on_ground = at or past the hard lean limit. */
void   rw_add(rw_acc_t *a, double dev, double speed, int dir, double dt, int on_ground);
double rw_net_rev(const rw_acc_t *a);
double rw_total_stage(const rw_acc_t *a, int hits, int came_up, int cut, int stage);
int    rw_pass(const rw_acc_t *a, int hits, int came_up, int cut, int stage);
double rw_total(const rw_acc_t *a, int hits, int came_up);                      /* stage 3 without the cut term */

void rw_es_init(rw_es_t *e, rw_gain_t start, int use_wind, unsigned seed);
/* r = reward of the drive that used e->cand, pass = it passed the stage test. Sets the next e->cand (the best at the end).
 * Returns 1 when finished (gave up; a stage pass is counted by the caller). */
int  rw_es_update(rw_es_t *e, double r, int pass);
#endif
