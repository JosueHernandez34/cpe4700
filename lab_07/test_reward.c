#include "reward.h"
#include <stdio.h>
#include <math.h>
static int fails, total;
#define CHECK(c, m) do { total++; if (c) printf("ok:   %s\n", m); else { printf("FAIL: %s\n", m); fails++; } } while (0)
/* a constant drive: lean dev, wheel speed, direction dir, 3 s; ground = on the ground the whole time */
static rw_acc_t drive(double dev, double speed, int dir, int ground)
{ rw_acc_t a = {0}; for (int i = 0; i < 3000; i++) rw_add(&a, dev, speed, dir, 0.001, ground); return a; }
static double R(double dev, double speed, int dir, int hits, int up, int cut, int st)
{ rw_acc_t a = drive(dev, speed, dir, 0); return rw_total_stage(&a, hits, up, cut, st); }
int main(void)
{
    CHECK(fabs(rw_band(0) - 1.0) < 1e-9 && fabs(rw_band(300) - 3.0) < 1e-9 && fabs(rw_band(900) - 3.0) < 1e-9 && fabs(rw_band(-200) - 1.0) < 1e-9, "band: 1 deg still, 3 deg at 300 edges/s, capped, none for backward speed");
    CHECK(R(0.5, 300, 1, 0, 1, 0, 3) > R(2.0, 0, 1, 0, 1, 0, 3), "stage 3: on balance and moving beats leaning 2 deg standing still");
    CHECK(R(2.5, 300, 1, 0, 1, 0, 3) > R(-2.5, 300, 1, 0, 1, 0, 3), "stage 3: leaning with the travel is allowed, against it is punished");
    CHECK(fabs(R(-0.5, -300, -1, 0, 1, 0, 3) - R(0.5, 300, 1, 0, 1, 0, 3)) < 1e-9, "backward drive mirrors forward");
    CHECK(R(0.5, 400, 1, 0, 1, 0, 2) > R(0.5, 150, 1, 0, 1, 0, 2), "stage 2: more net distance scores higher");
    CHECK(R(0.5, -300, 1, 0, 1, 0, 2) < R(0.5, 0, 1, 0, 1, 0, 2), "stage 2: the wrong way scores lower than standing still");
    CHECK(R(0.5, 0, 1, 0, 1, 0, 1) > R(0.5, 600, 1, 0, 1, 0, 1), "stage 1: staying still beats driving");
    CHECK(R(0.5, 300, 1, 2, 1, 0, 3) < R(0.5, 300, 1, 0, 1, 0, 3) - 9.9, "stage 3: each touch costs 5");
    CHECK(R(0.5, 300, 1, 0, 1, 1, 2) < R(0.5, 300, 1, 0, 1, 0, 2) - 14.9, "a cut-short drive (fall or runaway, also during the slow-down) costs 15");
    CHECK(R(0.5, 300, 1, 0, 0, 0, 3) < R(0.5, 300, 1, 0, 1, 0, 3) - 4.9, "never coming up costs 5");
    /* direction fairness: falling 5 deg (forward wedge) or 11 deg (back wedge) past balance, same ground time, same lean cap */
    { rw_acc_t f = drive(5.0, 0, 1, 1), b = drive(-11.0, 0, -1, 1);
      CHECK(fabs(rw_total_stage(&f, 1, 1, 0, 3) - rw_total_stage(&b, 1, 1, 0, 3)) < 1e-9, "fairness: lying on a wedge 5 deg out scores the same as 11 deg out");
      CHECK(fabs(rw_total_stage(&f, 1, 1, 0, 2) - rw_total_stage(&b, 1, 1, 0, 2)) < 1e-9, "fairness: same in stage 2"); }
    /* pass tests */
    { rw_acc_t a = drive(0.3, 0, 1, 0);
      CHECK(rw_pass(&a, 0, 1, 0, 1), "stage 1 passes standing still on balance");
      CHECK(!rw_pass(&a, 0, 1, 1, 1) && !rw_pass(&a, 1, 1, 0, 1) && !rw_pass(&a, 0, 0, 0, 1), "stage 1 fails if cut short, touched, or never up");
      rw_acc_t m = drive(0.3, 300, 1, 0), g = drive(3.0, 300, 1, 1);
      CHECK(rw_pass(&m, 0, 1, 0, 2) && rw_pass(&m, 0, 1, 0, 3), "stages 2 and 3 pass a clean drive the right way");
      CHECK(!rw_pass(&a, 0, 1, 0, 2), "stage 2 fails when it did not move");
      CHECK(!rw_pass(&g, 0, 1, 0, 2) && !rw_pass(&m, 1, 1, 0, 3) && !rw_pass(&g, 0, 1, 0, 3), "stage 2 fails on the ground all the time; stage 3 fails on any touch or ground time");
      rw_acc_t t = {0}; for (int i = 0; i < 3000; i++) rw_add(&t, 0.3, 300, 1, 0.001, i < 600);
      CHECK(rw_pass(&t, 3, 1, 0, 2) && !rw_pass(&t, 3, 1, 0, 3), "stage 2 allows touches (20 % on the ground), stage 3 does not"); }
    /* learner */
    rw_es_t e; rw_es_init(&e, (rw_gain_t){ 0.03, 0.001, 0.0010, 1.0 }, 1, 7);
    double best_seen = -1e9; int n = 0, changed_kd = 0;
    while (!e.done && n < 100) {
        double r = -(pow((e.cand.kp - 0.055) / 0.02, 2) + pow((e.cand.kd - 0.003) / 0.002, 2) + pow((e.cand.kv - 0.0018) / 0.0008, 2) + pow((e.cand.wind - 2.0) / 1.0, 2));
        if (r > best_seen) best_seen = r;
        if (fabs(e.cand.kd - 0.001) > 1e-9) changed_kd = 1;
        rw_es_update(&e, r, 0); n++;
    }
    CHECK(e.done && n == RW_ES_MAX, "learner gives up after the drive limit");
    double rb = -(pow((e.best.kp - 0.055) / 0.02, 2) + pow((e.best.kd - 0.003) / 0.002, 2) + pow((e.best.kv - 0.0018) / 0.0008, 2) + pow((e.best.wind - 2.0) / 1.0, 2));
    CHECK(fabs(rb - best_seen) < 1e-9, "learner ends on the best gains it saw");
    CHECK(e.cand.kp == e.best.kp && e.cand.wind == e.best.wind, "at the end the window gets the best gains");
    CHECK(changed_kd && e.best.wind >= RW_WIND_MIN && e.best.wind <= RW_WIND_MAX, "Kd gets explored and the slow-down time stays in range");
    rw_es_init(&e, (rw_gain_t){ 0.03, 0.001, 0.0010, 1.0 }, 1, 7);
    rw_es_update(&e, -5.0, 0); rw_gain_t c1 = e.cand; rw_es_update(&e, -3.0, 1);
    CHECK(e.cand.kp != c1.kp || e.cand.kd != c1.kd || e.cand.kv != c1.kv || e.cand.wind != c1.wind, "after a pass it keeps refining: the next drive tries nearby gains");
    rw_es_init(&e, (rw_gain_t){ 0.03, 0.001, 0.0010, 1.0 }, 0, 3);
    for (int i = 0; i < 10; i++) { rw_es_update(&e, -(double)i, 0); }
    CHECK(e.cand.wind == 1.0, "stage 1 leaves the slow-down time alone");
    printf("\n%d/%d checks passed\n", total - fails, total);
    return fails ? 1 : 0;
}
