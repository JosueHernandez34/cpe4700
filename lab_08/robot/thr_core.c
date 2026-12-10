/*
 * Lab 07 threaded build: the control thread, the log thread, the warning watcher and the shutdown.
 * See thr_shared.h for the design. The control pass is the same pass as control_loop() in main.c
 * (same order, same calls into balance_ctrl.c); what changed is who does the slow things:
 *   - CSV rows, run files and the settings-changes file: the log thread (20 ms absolute sleep)
 *   - every print: main (through the message queues and the status table)
 * and what was added: the stale-data warnings, the IMU hold of at most 30 ms, the controller-lost
 * latch, the per-pass timing.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <linux/input.h>

#include "encoder.h"
#include "gamepad.h"
#include "voice_thread.h"

/* Lab 08: when set, the speech thread supplies the speed and turn target instead of the sticks (set by main_thr.c --voice). */
voice_shared_t *g_voice = NULL;
#include "imu.h"
#include "pwm.h"
#include "thr_shared.h"
#include "thr_ctrl.h"

#define LOOP_NS         ((long)(ROBOT_LOOP_PERIOD_S * 1e9 + 0.5))
#define LOG_MS          ROBOT_LOG_PERIOD_MS
#define LEFT_CH         ROBOT_LEFT_CH
#define RIGHT_CH        ROBOT_RIGHT_CH
#define FEEDBACK_ENC    ROBOT_FEEDBACK_ENC
#define PITCH_ZERO_DEG  ROBOT_PITCH_RAW_UPRIGHT_DEG
#define BTN_ZERO_SPEED  BTN_SOUTH      /* B */
#define BTN_EXIT        BTN_START
#define BTN_TAKE_OVER   BTN_WEST       /* X on the Lab 06 pad */
#define BTN_TAKE_OVER_ALT BTN_NORTH    /* X on pads that report X and Y the other way round */
#define CAL_MAX_SPREAD  1.0

static long long now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static double wrap180(double a)
{
    if (!isfinite(a)) return 180.0;
    while (a > 180.0) a -= 360.0;
    while (a <= -180.0) a += 360.0;
    return a;
}

static void block_signals(void)     /* only main takes SIGINT and SIGTERM */
{
    sigset_t s;
    sigemptyset(&s);
    sigaddset(&s, SIGINT);
    sigaddset(&s, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &s, NULL);
}

/* ------------------------------------------------------------------ snapshot and messages */

void thr_snap_write(thr_snap_t *s, const double *vals)
{
    unsigned q = atomic_load_explicit(&s->seq, memory_order_relaxed);
    atomic_store_explicit(&s->seq, q + 1, memory_order_relaxed);     /* odd: write in progress */
    atomic_thread_fence(memory_order_release);
    for (int i = 0; i < S_COUNT; i++) atomic_store_explicit(&s->v[i], vals[i], memory_order_relaxed);
    atomic_store_explicit(&s->seq, q + 2, memory_order_release);     /* even: complete */
}

int thr_snap_read(thr_snap_t *s, double *vals)
{
    for (int tries = 0; tries < 1000; tries++) {
        unsigned q1 = atomic_load_explicit(&s->seq, memory_order_acquire);
        if (q1 & 1u) continue;
        for (int i = 0; i < S_COUNT; i++) vals[i] = atomic_load_explicit(&s->v[i], memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&s->seq, memory_order_relaxed) == q1) return 0;
    }
    return -1;
}

void thr_msg(thr_msgq_t *q, const char *fmt, ...)
{
    unsigned h = atomic_load_explicit(&q->head, memory_order_relaxed);
    unsigned t = atomic_load_explicit(&q->tail, memory_order_acquire);
    if (h - t >= THR_MSG_SLOTS) { atomic_fetch_add(&q->dropped, 1); return; }
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(q->text[h % THR_MSG_SLOTS], THR_MSG_LEN, fmt, ap);
    va_end(ap);
    atomic_store_explicit(&q->head, h + 1, memory_order_release);
}

static int msg_pop(thr_msgq_t *q, char *out)
{
    unsigned t = atomic_load_explicit(&q->tail, memory_order_relaxed);
    unsigned h = atomic_load_explicit(&q->head, memory_order_acquire);
    if (t == h) return 0;
    memcpy(out, q->text[t % THR_MSG_SLOTS], THR_MSG_LEN);
    atomic_store_explicit(&q->tail, t + 1, memory_order_release);
    return 1;
}

long thr_run_ms(const thr_t *T) { return (long)((now_ns() - T->t0_ns) / 1000000LL); }

/* One status entry, written by one thread only. The age is refreshed on every call while the source is bad. */
static void st_set(thr_t *T, int src, int state, long age_ms)
{
    thr_status_t *s = &T->st[src];
    int old = atomic_load_explicit(&s->state, memory_order_relaxed);
    if (state != ST_OK) atomic_store_explicit(&s->age_ms, age_ms, memory_order_relaxed);
    if (state == old) return;
    struct timespec w;
    clock_gettime(CLOCK_REALTIME, &w);
    atomic_store_explicit(&s->wall_ms, (long)w.tv_sec * 1000L + w.tv_nsec / 1000000L, memory_order_relaxed);
    atomic_store_explicit(&s->run_ms, thr_run_ms(T), memory_order_relaxed);
    atomic_store_explicit(&s->state, state, memory_order_relaxed);
    atomic_store_explicit(&s->seq, atomic_load_explicit(&s->seq, memory_order_relaxed) + 1, memory_order_release);
}

/* ------------------------------------------------------------------ control thread */

static void end_run(thr_t *T, int reason)
{
    static const char *WHY[] = { "", "time is up", "Stop pressed", "past the cutoff", "resting on a block stop",
                                 "log file could not be opened", "the controller was lost during a hold + drive run" };
    atomic_store(&T->tn->end_reason, reason);
    thr_msg(&T->qc, "Run ended: %s", WHY[reason >= 0 && reason <= END_PAD_LOST ? reason : 0]);
}

static int btn_x(void) { return gp_get_button(BTN_TAKE_OVER) || gp_get_button(BTN_TAKE_OVER_ALT); }

static void motors_off(void)
{
    pwm_set_duty(LEFT_CH, 0.0f);
    pwm_set_duty(RIGHT_CH, 0.0f);
}

static void *control_main(void *arg)
{
    thr_t *T = arg;
    ctrl_t *c = &T->c;
    tune_t *tn = T->tn;
    const char *err = NULL;
    block_signals();

    int prev_b = 0, prev_x = 0, was_live = 0, stopped = 0;
    int pad_seen = 0, pad_lost = 0, back_told = 0;
    int run_active = tn ? 0 : 1;
    int run_no = 0, mode = MODE_FREE;
    int calib_active = 0, cal_n = 0;
    long cal_t0 = 0;
    double cal_sum = 0.0, cal_lo = 1e9, cal_hi = -1e9;
    long live_since = -1;

    double raw0 = get_imu_pitch();
    int have_good = raw0 != 0.0;                    /* the IMU module returns exactly 0.0 when a read fails */
    double last_raw = raw0;
    long long last_good_ns = now_ns();
    double pitch = wrap180(PITCH_ZERO_DEG - raw0) - T->pitch_zero;
    double rate = 0.0;
    thr_x_t xs;                                     /* items 4, 6, 8: extra controller state (deadband offsets, exact ms counters) */
    thr_sfilt_t sf;                                 /* item 2: speed filter */
    thr_rate_t rt;                                  /* item 5: pitch rate from IMU updates */
    thr_x_init(&xs);
    thr_sfilt_reset(&sf);
    thr_rate_reset(&rt);
    long long prev_start_ns = 0;

    long hb_enc[2] = { enc_heartbeat(0), enc_heartbeat(1) };
    long long hb_enc_ns[2] = { now_ns(), now_ns() };
    long hb_pad = gp_heartbeat();
    long long hb_pad_ns = now_ns();

    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    long long deadline_ns = (long long)next.tv_sec * 1000000000LL + next.tv_nsec;

    while (!atomic_load(&T->stop)) {
        long long t_start = now_ns();
        double dt_s = prev_start_ns ? (double)(t_start - prev_start_ns) / 1e9 : LOOP_MS_DT;    /* item 4: measured pass-to-pass time */
        prev_start_ns = t_start;
        long late_ns = (long)(t_start - deadline_ns);
        long t_ms = (long)((t_start - T->t0_ns) / 1000000LL);
        if (late_ns > LOOP_NS) T->n_overrun++;

        /* 0. Settings and buttons from the tuning window. */
        double kv_slider = c->kv, speed_value = 0.0;
        if (tn) {
            if (atomic_load(&tn->quit)) break;
            c->theta0 = atomic_load(&tn->theta0);
            c->kp = atomic_load(&tn->kp);
            c->ki = atomic_load(&tn->ki);
            c->kd = atomic_load(&tn->kd);
            mode = atomic_load(&tn->mode);
            kv_slider = atomic_load(&tn->kv);
            c->kv = ctrl_mode_kv(mode, kv_slider);
            c->deadband_on = atomic_load(&tn->deadband_on);
            speed_value = atomic_load(&tn->speed_value);

            if (atomic_exchange(&tn->stop_req, 0) && run_active) {
                end_run(T, END_STOPPED);
                run_active = 0;
            }
            if (atomic_exchange(&tn->calib_req, 0)) {
                if (run_active || calib_active) {
                    atomic_store(&tn->calib_state, CAL_REFUSED);
                } else {
                    calib_active = 1; cal_n = 0; cal_sum = 0.0; cal_lo = 1e9; cal_hi = -1e9;
                    cal_t0 = t_ms;
                    atomic_store(&tn->calib_state, CAL_SAMPLING);
                    thr_msg(&T->qc, "Calibrating the zero: hold the robot still at its balance point for 3 s.");
                }
            }
            if (atomic_exchange(&tn->start_req, 0) && !run_active && !calib_active) {
                ctrl_rearm(c);
                thr_x_rearm(&xs);
                stopped = 0;
                run_no++;
                atomic_store(&tn->run_no, run_no);
                atomic_store(&T->log_failed, 0);
                run_active = 1;                     /* the log thread opens the run file when it sees the new run number */
                live_since = -1;
                atomic_store(&tn->end_reason, END_NONE);
                thr_msg(&T->qc, "Run %d started (%s%s). Hold the robot near %.1f deg.", run_no,
                        mode == MODE_DRIVE ? "hold + drive" : "free balance", c->deadband_on ? "" : ", deadband off", c->theta0);
            }
            if (run_active && atomic_exchange(&T->log_failed, 0)) {
                end_run(T, END_LOG_FAILED);
                run_active = 0;
            }
        }

        /* 1. Gamepad. Losing it does not end the run: speed and steering go to neutral, the balance loop keeps going,
         * and the pad stays ignored until it is back and X is pressed. START still ends the run. */
        int pad = T->timing ? 0 : gp_is_connected();
        if (pad) pad_seen = 1;
        int xnow = pad ? btn_x() : 0;
        if (!T->timing) {
            if (pad_seen && !pad && !pad_lost) { pad_lost = 1; back_told = 0; }
            if (pad_lost && pad) {
                if (!back_told) { thr_msg(&T->qc, "Controller is back. Press X to take control (speed and steering stay at 0 until then)."); back_told = 1; }
                if (xnow && !prev_x) { pad_lost = 0; thr_msg(&T->qc, "Controller control taken back (X). Speed starts from 0."); }
            }
            if (pad) {
                long hb = gp_heartbeat();
                if (hb != hb_pad) { hb_pad = hb; hb_pad_ns = t_start; }
            } else {
                hb_pad_ns = t_start;                /* grace period after a reconnect */
            }
            long pad_age = (long)((t_start - hb_pad_ns) / 1000000LL);
            if (pad_seen && !pad) st_set(T, SRC_PAD, ST_FAILED, 0);
            else st_set(T, SRC_PAD, (t_start - hb_pad_ns) > (long long)THR_LIM_PAD_MS * 1000000LL ? ST_STALE : ST_OK, pad_age);
        }
        prev_x = xnow;
        if (pad && gp_get_button(BTN_EXIT)) break;

        int drive = tn ? (mode == MODE_DRIVE) : T->drive;
        int sticks = drive && pad && !pad_lost;
        double ly = sticks ? gp_get_axis(GP_AXIS_LY) : 0.0;
        double rx = sticks ? gp_get_axis(GP_AXIS_RX) : 0.0;
        if (g_voice && drive && !pad_lost) {                 /* Lab 08: voice target replaces the sticks (same units, +1 steer = left) */
            ly = -atomic_load(&g_voice->speed) / SPEED_MAX;
            rx = -atomic_load(&g_voice->turn) * ROBOT_STEER_SIGN;
        }
        int b = pad ? gp_get_button(BTN_ZERO_SPEED) : 0;
        if (b && !prev_b) {
            stopped = 1; ctrl_zero_speed(c);
            if (g_voice) { atomic_store(&g_voice->speed, 0.0); atomic_store(&g_voice->turn, 0.0); }   /* pad stop button also clears the voice target */
            thr_msg(&T->qc, "STOP (say stop, or the target is already 0, to resume)");
        }
        prev_b = b;
        if (stopped && ly == 0.0 && rx == 0.0 && !b) { stopped = 0; thr_msg(&T->qc, "Resumed"); }
        double want_speed = pad_lost ? 0.0 : (tn ? ctrl_mode_speed_target(mode, speed_value, ly) : ctrl_stick_speed(ly));
        ctrl_set_speed(c, stopped ? 0.0 : want_speed, LOOP_MS_DT);
        double steer = (stopped || pad_lost) ? 0.0 : (tn ? ctrl_mode_steer(mode, rx) : ctrl_stick_steer(rx));

        /* 2. Measurements. A failed IMU read (exactly 0.0) keeps the last good value for at most THR_LIM_IMU_MS;
         * after that the 0.0 goes through, becomes a pitch of about 175 deg and trips the cutoff as before. */
        long long t_imu0 = now_ns();
        double raw = get_imu_pitch();
        long long t_imu1 = now_ns();
        if (raw != 0.0) {
            have_good = 1; last_raw = raw; last_good_ns = t_imu1;
        } else if (have_good && (t_imu1 - last_good_ns) <= (long long)THR_LIM_IMU_MS * 1000000LL) {
            raw = last_raw;
        }
        long imu_age = (long)((t_imu1 - last_good_ns) / 1000000LL);
        st_set(T, SRC_IMU, (t_imu1 - last_good_ns) > (long long)THR_LIM_IMU_MS * 1000000LL ? ST_STALE : ST_OK, imu_age);

        pitch = wrap180(PITCH_ZERO_DEG - raw) - T->pitch_zero;
        rate = thr_rate_update(&rt, (double)(t_imu1 - T->t0_ns) / 1e9, pitch);
        if (tn && calib_active) {
            double rf = wrap180(PITCH_ZERO_DEG - raw);
            cal_sum += rf; cal_n++;
            if (rf < cal_lo) cal_lo = rf;
            if (rf > cal_hi) cal_hi = rf;
            long cal_ms = t_ms - cal_t0;
            atomic_store(&tn->calib_left, 3.0 - cal_ms / 1000.0 > 0.0 ? 3.0 - cal_ms / 1000.0 : 0.0);
            if (cal_ms >= 3000 && cal_n > 0) {
                calib_active = 0;
                if (cal_hi - cal_lo > 2.0 * CAL_MAX_SPREAD) {
                    atomic_store(&tn->calib_state, CAL_MOVED);
                    thr_msg(&T->qc, "Calibration failed: the robot moved %.2f deg. Zero unchanged.", cal_hi - cal_lo);
                } else {
                    double old_zero = T->pitch_zero, zero = cal_sum / cal_n;
                    int keep = c->stops_valid;
                    double f_raw = c->stop_fwd + old_zero, b_raw = c->stop_back + old_zero;
                    if (keep) ctrl_set_stops(c, f_raw - zero, b_raw - zero);
                    if (T->save_zero) T->save_zero(zero, keep, f_raw, b_raw);   /* small file write; no run is active, motors are off */
                    T->pitch_zero = zero;
                    pitch = rf - zero;
                    thr_rate_reset(&rt); rate = 0.0;
                    atomic_store(&tn->calib_zero, zero);
                    atomic_store(&tn->calib_state, CAL_DONE);
                    atomic_fetch_add(&tn->calib_seq, 1);
                    thr_msg(&T->qc, "Zero is now %+.3f deg (raw frame), moved %.2f deg during the measurement.", zero, cal_hi - cal_lo);
                }
            }
        }
        double speed_raw = enc_get_speed(FEEDBACK_ENC);
        double speed = thr_sfilt_update(&sf, (double)(t_start - T->t0_ns) / 1e9, speed_raw);    /* item 2 */
        for (int e = 0; e < 2; e++) {
            long hb = enc_heartbeat(e);
            if (hb != hb_enc[e]) { hb_enc[e] = hb; hb_enc_ns[e] = t_start; }
            long age = (long)((t_start - hb_enc_ns[e]) / 1000000LL);
            st_set(T, e == 0 ? SRC_ENC0 : SRC_ENC1, (t_start - hb_enc_ns[e]) > (long long)THR_LIM_ENC_MS * 1000000LL ? ST_STALE : ST_OK, age);
        }

        /* 3. Controller, then write exactly what is logged. */
        ctrl_in_t in = { pitch, rate, speed, steer };
        ctrl_out_t out;
        thr_out_t tout;
        int live = 0;
        double after_db = 0.0;
        if (run_active) {
            live = thr_ctrl_update(c, &xs, &in, &tout, dt_s);
            out = tout.o;
            after_db = tout.after_db;
        } else {
            memset(&out, 0, sizeof out);
            out.pitch_target = c->theta0;
            out.error = out.pitch_target - pitch;
        }
        if (live && !was_live) thr_msg(&T->qc, "Motors LIVE");
        was_live = live;
        if (c->tripped && run_active && !T->timing) {
            if (!tn) {
                err = c->block_rest_ms >= BLOCK_REST_MS ? "resting on a block stop" : "cutoff exceeded";
            } else {
                end_run(T, c->block_rest_ms >= BLOCK_REST_MS ? END_BLOCK_REST : END_CUTOFF);
                run_active = 0;
            }
        }
        if (tn && run_active) {
            double secs = atomic_load(&tn->run_secs);
            if (live && live_since < 0) live_since = t_ms;
            double left_s = (secs > 0.0 && live_since >= 0) ? secs - (t_ms - live_since) / 1000.0 : secs;
            atomic_store(&tn->run_left, left_s > 0.0 ? left_s : 0.0);
            if (secs > 0.0 && live_since >= 0 && left_s <= 0.0) {
                end_run(T, END_TIMER);
                run_active = 0;
                live = 0;
                out.left = out.right = 0.0;
            }
        }
        if (T->timing) { out.left = out.right = 0.0; }          /* timing run: the PWM is only ever written with 0 */
        float l = (float)out.left, rr = (float)out.right;
        long long t_pwm0 = now_ns();
        if (pwm_set_duty(LEFT_CH, l) < 0 || pwm_set_duty(RIGHT_CH, rr) < 0) {
            err = "pwm_set_duty failed";
            break;
        }
        long long t_end = now_ns();
        if (tn) {
            atomic_store(&tn->pitch, pitch);
            atomic_store(&tn->pitch_target, out.pitch_target);
            atomic_store(&tn->speed, speed);
            atomic_store(&tn->speed_cmd, c->speed_cmd);
            atomic_store(&tn->left, (double)l);
            atomic_store(&tn->right, (double)rr);
            atomic_store(&tn->trip_reason, c->block_rest_ms >= BLOCK_REST_MS ? 2 : 1);
            atomic_store(&tn->state, !run_active ? 4 : (c->tripped ? 3 : (live ? 2 : (c->armed ? 1 : 0))));
        }

        /* 4. Publish this pass. The log thread and the status line read it; nobody waits for anybody. */
        double work_us = (double)(t_end - t_start) / 1000.0;
        T->work_sum_us += work_us;
        if (work_us > T->work_max_us) T->work_max_us = work_us;
        double snap[S_COUNT];
        snap[S_PASS] = (double)(atomic_load_explicit(&T->n_pass, memory_order_relaxed) + 1);
        snap[S_T_MS] = (double)(t_start - T->t0_ns) / 1e6;
        snap[S_SPEED_CMD] = c->speed_cmd; snap[S_SPEED] = speed; snap[S_PITCH] = pitch;
        snap[S_PITCH_TARGET] = out.pitch_target; snap[S_ERROR] = out.error; snap[S_PID] = out.pid_output;
        snap[S_LEFT] = (double)l; snap[S_RIGHT] = (double)rr; snap[S_PASS_US] = work_us;
        snap[S_DB_OUT] = after_db; snap[S_RATE_RAW] = rt.raw; snap[S_RATE] = rate; snap[S_SPEED_RAW] = speed_raw;
        snap[S_RUN_NO] = run_no; snap[S_RUN_ACTIVE] = run_active;
        snap[S_STATE] = !run_active ? 4 : (c->tripped ? 3 : (live ? 2 : (c->armed ? 1 : 0)));
        snap[S_P_THETA0] = c->theta0; snap[S_P_KP] = c->kp; snap[S_P_KI] = c->ki; snap[S_P_KD] = c->kd;
        snap[S_P_KV] = c->kv; snap[S_P_KV_SLIDER] = kv_slider; snap[S_P_MODE] = mode;
        snap[S_P_DB] = c->deadband_on; snap[S_P_SPEEDVAL] = speed_value;
        thr_snap_write(&T->snap, snap);
        atomic_store_explicit(&T->n_pass, (long)snap[S_PASS], memory_order_relaxed);

        if (T->rec) {
            long n = atomic_load_explicit(&T->rec_n, memory_order_relaxed);
            if (n < T->rec_cap) {
                thr_rec_t *r = &T->rec[n];
                r->pass = n; r->t_us = (long)((t_start - T->t0_ns) / 1000); r->work_us = (long)(t_end - t_start) / 1000;
                r->imu_us = (long)(t_imu1 - t_imu0) / 1000; r->pwm_us = (long)(t_end - t_pwm0) / 1000;
                r->late_us = late_ns / 1000; r->raw_pitch = raw; r->speed = speed;
                atomic_store_explicit(&T->rec_n, n + 1, memory_order_relaxed);
            }
        }
        if (T->timing && t_ms >= (long)(T->timing_secs * 1000.0)) break;
        if (err) break;

        next.tv_nsec += LOOP_NS;
        if (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        deadline_ns = (long long)next.tv_sec * 1000000000LL + next.tv_nsec;
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    motors_off();
    T->err = err;
    if (tn) {
        tn->err = err;
        atomic_store(&tn->done, 1);
    }
    atomic_store(&T->ctrl_done, 1);
    atomic_store(&T->stop, 1);
    return NULL;
}

/* ------------------------------------------------------------------ log thread */

static const char *DEBUG_HEADER = "time_ms,output_after_deadband,pitch_rate_raw_dps,pitch_rate_filtered_dps,pass_time_us,speed_before_filter\n";

static FILE *open_run_file(thr_t *T, const double *s, FILE **dbg)
{
    tune_t *tn = T->tn;
    char stamp[32];
    time_t wall = time(NULL);
    struct tm tmv;
    localtime_r(&wall, &tmv);
    strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tmv);
    int idx = 1 - atomic_load(&tn->log_idx);
    snprintf(tn->log_buf[idx], sizeof tn->log_buf[idx], "lab07thr_%s_run%d_%s_th%g_kp%g_ki%g_kd%g_kv%g%s.csv", stamp, (int)s[S_RUN_NO],
             (int)s[S_P_MODE] == MODE_DRIVE ? "drive" : "free", s[S_P_THETA0], s[S_P_KP], s[S_P_KI], s[S_P_KD], s[S_P_KV],
             s[S_P_DB] != 0.0 ? "" : "_nodb");
    FILE *f = fopen(tn->log_buf[idx], "w");
    if (!f) {
        thr_msg(&T->ql, "Could not open %s: %s", tn->log_buf[idx], strerror(errno));
        atomic_store(&T->log_failed, 1);
        return NULL;
    }
    fprintf(f, "time_ms,target_speed,measured_speed,pitch_deg,pitch_target_deg,error_deg,pid_output,left_pwm,right_pwm\n");
    char dname[260];
    snprintf(dname, sizeof dname, "%s", tn->log_buf[idx]);
    char *dot = strrchr(dname, '.');
    if (dot) strcpy(dot, "_debug.csv");
    *dbg = fopen(dname, "w");
    if (*dbg) fputs(DEBUG_HEADER, *dbg);
    else thr_msg(&T->ql, "Could not open %s: %s (the run goes on without it)", dname, strerror(errno));
    atomic_store(&tn->log_idx, idx);
    return f;
}

static void *log_main(void *arg)
{
    thr_t *T = arg;
    tune_t *tn = T->tn;
    block_signals();

    FILE *f = tn ? NULL : T->console_log;          /* console run: main opens and closes the file */
    FILE *fd = tn ? NULL : T->console_debug;       /* debug CSV, same rule */
    int cur_run = -1;
    unsigned voice_seen = 0;
    long tick = 0, tick0 = -1;
    double last_set[9];
    int have_last = 0;
    const long long period = (long long)LOG_MS * 1000000LL;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    long long next_ns = (long long)next.tv_sec * 1000000000LL + next.tv_nsec;

    while (!atomic_load(&T->stop)) {
        double s[S_COUNT];
        if (thr_snap_read(&T->snap, s) == 0 && s[S_PASS] > 0.0) {
            if (tn) {
                double now[9] = { s[S_P_THETA0], s[S_P_KP], s[S_P_KI], s[S_P_KD], s[S_P_KV_SLIDER], s[S_P_MODE], s[S_P_DB], s[S_P_SPEEDVAL], 0.0 };
                if (!have_last) { memcpy(last_set, now, sizeof last_set); have_last = 1; }
                int changed = 0;
                for (int i = 0; i < 8; i++) if (now[i] != last_set[i]) changed = 1;
                if (changed && T->changes) {
                    fprintf(T->changes, "%ld,%.4f,%.5f,%.5f,%.5f,%.5f,%d,%d,%.0f\n", (long)s[S_T_MS], now[0], now[1], now[2], now[3],
                            now[4], (int)now[5], (int)now[6], now[7]);
                    fflush(T->changes);
                    memcpy(last_set, now, sizeof last_set);
                }
                if (f && ((int)s[S_RUN_NO] != cur_run || s[S_RUN_ACTIVE] == 0.0)) { fclose(f); f = NULL; cur_run = -1; if (fd) { fclose(fd); fd = NULL; } }
                if (!f && s[S_RUN_ACTIVE] != 0.0 && (int)s[S_RUN_NO] != cur_run) {
                    cur_run = (int)s[S_RUN_NO];
                    f = open_run_file(T, s, &fd);
                    tick0 = tick;
                }
            }
            if (f && s[S_RUN_ACTIVE] != 0.0) {
                if (tick0 < 0) tick0 = tick;
                if (g_voice) {            /* Lab 08 columns: time_ms,recognized_command,audio_feedback,target_speed,target_turn,pitch_deg,pitch_target_deg,left_pwm,right_pwm */
                    unsigned vs = atomic_load(&g_voice->seq);
                    int fresh = (vs != voice_seen);
                    voice_seen = vs;
                    fprintf(f, "%ld,%s,%d,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f\n", (tick - tick0) * LOG_MS,
                            fresh ? vc_name(atomic_load(&g_voice->last_cmd)) : "", fresh, atomic_load(&g_voice->speed),
                            atomic_load(&g_voice->turn), s[S_PITCH], s[S_PITCH_TARGET], s[S_LEFT], s[S_RIGHT]);
                } else
                fprintf(f, "%ld,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", (tick - tick0) * LOG_MS, s[S_SPEED_CMD], s[S_SPEED],
                        s[S_PITCH], s[S_PITCH_TARGET], s[S_ERROR], s[S_PID], s[S_LEFT], s[S_RIGHT]);
                if (fd) fprintf(fd, "%ld,%.4f,%.3f,%.3f,%.0f,%.1f\n", (tick - tick0) * LOG_MS, s[S_DB_OUT], s[S_RATE_RAW], s[S_RATE], s[S_PASS_US], s[S_SPEED_RAW]);
                T->rows_written++;
            }
        }
        next_ns += period;
        long long now = now_ns();
        if (now > next_ns + period) {                       /* fell behind: skip ticks, keep the row times honest, count them */
            long skip = (long)((now - next_ns) / period);
            next_ns += skip * period;
            tick += skip;
            T->rows_dropped += skip;
        }
        next.tv_sec = next_ns / 1000000000LL;
        next.tv_nsec = next_ns % 1000000000LL;
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        tick++;
    }
    if (tn && f) fclose(f);
    if (tn && fd) fclose(fd);
    if (!tn && f) fflush(f);
    if (!tn && fd) fflush(fd);
    if (T->changes) fflush(T->changes);
    return NULL;
}

/* ------------------------------------------------------------------ start, watcher, shutdown */

int thr_start(thr_t *T)
{
    T->t0_ns = now_ns();
    T->watch_pass_change_ns = T->t0_ns;
    T->watch_next_status_ns = T->t0_ns + 1000000000LL;
    if (pthread_create(&T->th_log, NULL, log_main, T) != 0) return -1;
    if (pthread_create(&T->th_ctrl, NULL, control_main, T) != 0) {
        atomic_store(&T->stop, 1);
        pthread_join(T->th_log, NULL);
        return -1;
    }
    T->started = 1;
    return 0;
}

void thr_request_stop(thr_t *T) { atomic_store(&T->stop, 1); }

static void print_status(FILE *out, int src, int state, long age, long wall_ms, long run_ms, int again)
{
    static const char *NAME[SRC_COUNT] = { "IMU", "encoder 0", "encoder 1", "gamepad", "control thread" };
    time_t sec = wall_ms / 1000;
    struct tm tmv;
    localtime_r(&sec, &tmv);
    char hms[16];
    strftime(hms, sizeof hms, "%H:%M:%S", &tmv);
    fprintf(out, "%s.%03ld (run %.1f s) ", hms, wall_ms % 1000, run_ms / 1000.0);
    if (state == ST_OK) {
        fprintf(out, "%s: ok again after %ld ms\n", NAME[src], age);
    } else if (src == SRC_PAD && state == ST_FAILED) {
        fprintf(out, "WARNING gamepad: controller disconnected%s. Speed and steering go to 0 and the bot keeps balancing; "
                     "when it is back press X to take control.\n", again ? " (still)" : "");
    } else if (src == SRC_IMU) {
        fprintf(out, "WARNING IMU: no good read for %ld ms (limit %d ms)%s\n", age, THR_LIM_IMU_MS, again ? " (still)" : "");
    } else {
        int lim = src == SRC_PAD ? THR_LIM_PAD_MS : (src == SRC_CTRL ? THR_LIM_CTRL_MS : THR_LIM_ENC_MS);
        fprintf(out, "WARNING %s: %s for %ld ms (limit %d ms)%s\n", NAME[src],
                src == SRC_CTRL ? "no new pass" : "worker thread heartbeat unchanged", age, lim, again ? " (still)" : "");
    }
}

void thr_watch(thr_t *T, FILE *out)
{
    char line[THR_MSG_LEN];
    while (msg_pop(&T->qc, line)) fprintf(out, "%s\n", line);
    while (msg_pop(&T->ql, line)) fprintf(out, "%s\n", line);
    long long now = now_ns();

    if (T->started && !atomic_load(&T->ctrl_done)) {           /* the control thread must keep counting passes (warning only) */
        double pass = (double)atomic_load_explicit(&T->n_pass, memory_order_relaxed);
        if (pass != T->watch_last_pass) {
            T->watch_last_pass = pass;
            T->watch_pass_change_ns = now;
            st_set(T, SRC_CTRL, ST_OK, 0);
        } else {
            long age = (long)((now - T->watch_pass_change_ns) / 1000000LL);
            if (now - T->watch_pass_change_ns >= (long long)THR_LIM_CTRL_MS * 1000000LL) st_set(T, SRC_CTRL, ST_STALE, age);
        }
    }
    for (int src = 0; src < SRC_COUNT; src++) {
        thr_status_t *s = &T->st[src];
        unsigned sq = atomic_load_explicit(&s->seq, memory_order_acquire);
        int state = atomic_load_explicit(&s->state, memory_order_relaxed);
        long age = atomic_load_explicit(&s->age_ms, memory_order_relaxed);
        long wall = atomic_load_explicit(&s->wall_ms, memory_order_relaxed);
        long runm = atomic_load_explicit(&s->run_ms, memory_order_relaxed);
        if (sq != T->seen_seq[src]) {
            T->seen_seq[src] = sq;
            print_status(out, src, state, age, wall, runm, 0);
            T->last_repeat_ns[src] = now;
        } else if (state != ST_OK && now - T->last_repeat_ns[src] >= 1000000000LL) {
            struct timespec w;
            clock_gettime(CLOCK_REALTIME, &w);
            print_status(out, src, state, age, (long)w.tv_sec * 1000L + w.tv_nsec / 1000000L, thr_run_ms(T), 1);
            T->last_repeat_ns[src] = now;
        }
    }
    if (T->started && !atomic_load(&T->ctrl_done) && now >= T->watch_next_status_ns) {
        static const char *STATE[] = { "waiting: hold the robot near the target", "armed", "LIVE", "TRIPPED", "idle (no run)" };
        double s[S_COUNT];
        if (thr_snap_read(&T->snap, s) == 0) {
            int st = (int)s[S_STATE];
            fprintf(out, "t %4.0f s  pitch %+6.2f deg (target %+.1f)  speed %+7.0f edges/s  %s\n", s[S_T_MS] / 1000.0, s[S_PITCH],
                    s[S_PITCH_TARGET], s[S_SPEED], STATE[st >= 0 && st <= 4 ? st : 4]);
        }
        T->watch_next_status_ns += 1000000000LL;
    }
    fflush(out);
}

static int join_timeout(pthread_t th, int ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += ms / 1000;
    ts.tv_nsec += (long)(ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
    return pthread_timedjoin_np(th, NULL, &ts);
}

/* Order: stop flag; the control thread zeroes both PWM channels as its last act and ends; join control, join log
 * (it closes its files); main writes zero to both channels once more. A control thread that does not end within the
 * timeout is given up on: main writes zero (Josue 11/25 06:58, decision 2) and the caller goes on with the cleanup. */
int thr_shutdown(thr_t *T, FILE *out)
{
    int rc = 0;
    atomic_store(&T->stop, 1);
    if (T->started) {
        if (join_timeout(T->th_ctrl, THR_JOIN_TIMEOUT_MS) != 0) {
            fprintf(out, "WARNING control thread did not stop within %d ms. Main writes 0 to both PWM channels now.\n", THR_JOIN_TIMEOUT_MS);
            motors_off();
            rc = -1;
        }
        if (join_timeout(T->th_log, THR_JOIN_TIMEOUT_MS) != 0) {
            fprintf(out, "WARNING log thread did not stop within %d ms.\n", THR_JOIN_TIMEOUT_MS);
            rc = -1;
        }
        T->started = 0;
    }
    if (rc == 0) motors_off();
    thr_watch(T, out);
    long d = atomic_load(&T->qc.dropped) + atomic_load(&T->ql.dropped);
    if (T->rows_dropped || d)
        fprintf(out, "Log thread skipped %ld rows because it fell behind; %ld messages were dropped.\n", T->rows_dropped, d);
    return rc;
}
