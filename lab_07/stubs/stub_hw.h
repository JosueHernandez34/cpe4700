#ifndef STUB_HW_H
#define STUB_HW_H
/* Fake imu, pwm, encoder and gamepad for the off-robot checks of the threaded build (test_thr).
 * They have the same function names as the real modules, so thr_core.c and balance_ctrl.c are linked unchanged. No hardware, no threads of their own. */
#include <pthread.h>
#include <stdatomic.h>

#define STUB_HIST 400000

typedef struct {
    _Atomic double imu_raw;            /* value get_imu_pitch() returns (raw frame: pitch from zero = 180 - imu_raw when the zero is 0) */
    _Atomic double imu_wobble;         /* deg added to it, changes every call so every pass sees a different pitch */
    _Atomic int    imu_fail;           /* 1 = a failed read (returns exactly 0.0, like the real module) */
    _Atomic double enc_speed;
    _Atomic int    enc_freeze[2];      /* 1 = the encoder heartbeat stops counting */
    _Atomic long   enc_frozen[2];
    _Atomic int    pad_conn;
    _Atomic double axis[8];
    _Atomic int    btn[0x300];
    _Atomic int    pad_freeze;
    _Atomic long   pad_frozen;
    _Atomic int    pwm_hang;           /* 1 = the first thread that writes the PWM blocks there until this goes back to 0 */
    _Atomic int    hang_claimed;
    pthread_t      hang_thread;
    _Atomic double pwm_last[2];
    _Atomic long   pwm_calls;
    _Atomic long   hist_n;             /* completed (left, right) writes */
    int            hist_l[STUB_HIST];  /* duty * 1000, rounded */
    int            hist_r[STUB_HIST];
} stub_t;

extern stub_t stub;
void stub_reset(void);
void stub_freeze_enc(int e, int on);
void stub_freeze_pad(int on);
void stub_set_pad(int connected, double ly);     /* like the module: a lost pad zeroes every axis and button */
int  stub_pair_written(double left, double right);   /* was this (left, right), rounded to 3 decimals, ever written to the PWM? */
#endif
