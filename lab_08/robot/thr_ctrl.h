#ifndef THR_CTRL_H
#define THR_CTRL_H

/*
 * Lab 07 threaded build: the control changes Josue approved on 11/25 15:50 (audit items 2, 4, 5, 6, 8, 9).
 * balance_ctrl.c / balance_ctrl.h are NOT changed (the polling build stays the 12/2 fallback): thr_ctrl_update() is a
 * copy of ctrl_update() with the changes below, and uses the same ctrl_t, ctrl_in_t and ctrl_out_t types.
 * No hardware in here, so test_thr_ctrl.c can check every item with fake numbers.
 *
 *   item 2  thr_sfilt_*   speed filter: the speed that feeds the pitch target is a 50 ms moving average, refreshed every 20 ms
 *   item 4  dt            thr_ctrl_update() takes the MEASURED pass time; the integral and the ms counters use it
 *   item 5  thr_rate_*    pitch rate for the D term: difference between IMU updates (about 10 ms apart) over the measured
 *                         time between them, then a first-order filter (ROBOT_RATE_FILTER). No gyro.
 *   item 6  db_pos/db_neg deadband compensation with separate offsets for positive and negative output. BOTH START AT THE
 *                         OLD VALUE (ROBOT_DEADBAND_DUTY), so behavior is unchanged until Josue confirms new offsets.
 *   item 8  block rest    the "resting on a block stop" timer counts only while the wheel speed is near zero
 *   item 9  after_db      the output after the deadband is returned for the debug CSV
 */
#include "balance_ctrl.h"

/* ---- item 2: speed filter ---- */
#define THR_SPEED_WINDOW_S   0.050      /* moving average length */
#define THR_SPEED_UPDATE_S   0.020      /* the filtered speed is recomputed this often and held in between */
#define THR_SFILT_N          512

typedef struct {
    double t[THR_SFILT_N], v[THR_SFILT_N];
    int    head, count;
    double out, next_t;
    int    have;
} thr_sfilt_t;

void   thr_sfilt_reset(thr_sfilt_t *f);
double thr_sfilt_update(thr_sfilt_t *f, double t_s, double raw_speed);   /* call once per pass; returns the held filtered speed */

/* ---- item 5: pitch rate from IMU updates ---- */
#define THR_RATE_FORCE_S     0.015      /* no change in the pitch for this long: count it as an update with no change (a rest value) */

typedef struct {
    double last_pitch, last_t;
    double raw;                         /* last unfiltered rate, deg/s (for the debug CSV) */
    double rate;                        /* filtered rate, deg/s: what the D term uses */
    int    have;
} thr_rate_t;

void   thr_rate_reset(thr_rate_t *r);
double thr_rate_update(thr_rate_t *r, double t_s, double pitch_deg);     /* call once per pass; returns the filtered rate */

/* ---- items 4, 6, 8, 9: the controller ---- */
#define THR_BLOCK_SPEED_EPS  200.0      /* edges/s: wheel speed below this counts as "near zero" for the block-rest timer (PROPOSED, Josue to confirm) */

typedef struct {
    double db_pos, db_neg;              /* deadband compensation, duty, for positive and negative output */
    double block_speed_eps;
    double in_band_s, block_rest_s;     /* the ms counters in ctrl_t are whole ms; these keep the measured time exactly */
} thr_x_t;

typedef struct {
    ctrl_out_t o;
    double after_db;                    /* duty: the output after the deadband, before steering and the clamp */
} thr_out_t;

void thr_x_init(thr_x_t *x);
void thr_x_rearm(thr_x_t *x);           /* call together with ctrl_rearm() */
int  thr_ctrl_update(ctrl_t *c, thr_x_t *x, const ctrl_in_t *in, thr_out_t *out, double dt_s);

#endif
