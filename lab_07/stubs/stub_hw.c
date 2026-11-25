#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include <math.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include "stub_hw.h"
#include "encoder.h"
#include "gamepad.h"
#include "imu.h"
#include "pwm.h"

stub_t stub;

static long now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long)t.tv_sec * 1000L + t.tv_nsec / 1000000L;
}

void stub_reset(void)
{
    memset(&stub, 0, sizeof stub);
    atomic_store(&stub.imu_raw, 178.0);          /* pitch 2.0 deg from a zero of 0 = the default balance angle */
    atomic_store(&stub.pad_conn, 1);
}

void stub_freeze_enc(int e, int on)
{
    if (on) atomic_store(&stub.enc_frozen[e], now_ms() / 10);
    atomic_store(&stub.enc_freeze[e], on);
}

void stub_freeze_pad(int on)
{
    if (on) atomic_store(&stub.pad_frozen, now_ms() / 10);
    atomic_store(&stub.pad_freeze, on);
}

void stub_set_pad(int connected, double ly)
{
    if (!connected) {
        for (int i = 0; i < 8; i++) atomic_store(&stub.axis[i], 0.0);
        for (int i = 0; i < 0x300; i++) atomic_store(&stub.btn[i], 0);
    } else {
        atomic_store(&stub.axis[GP_AXIS_LY], ly);
    }
    atomic_store(&stub.pad_conn, connected);
}

int stub_pair_written(double left, double right)
{
    int l = (int)lround(left * 1000.0), r = (int)lround(right * 1000.0);
    long n = atomic_load(&stub.hist_n);
    if (n > STUB_HIST) n = STUB_HIST;
    for (long i = n - 1; i >= 0; i--)
        if (stub.hist_l[i] == l && stub.hist_r[i] == r) return 1;
    return 0;
}

/* ---- imu ---- */
double get_imu_pitch()
{
    static _Atomic long calls;
    long n = atomic_fetch_add(&calls, 1);
    if (atomic_load(&stub.imu_fail)) return 0.0;
    return atomic_load(&stub.imu_raw) + atomic_load(&stub.imu_wobble) * sin(0.37 * (double)n);
}

/* ---- pwm ---- */
int pwm_set_duty(int channel, float duty)
{
    if (channel < 0 || channel > 1) return -1;
    if (atomic_load(&stub.pwm_hang)) {
        int expected = 0;
        if (atomic_compare_exchange_strong(&stub.hang_claimed, &expected, 1)) stub.hang_thread = pthread_self();
        if (pthread_equal(pthread_self(), stub.hang_thread))
            while (atomic_load(&stub.pwm_hang)) usleep(1000);
    }
    atomic_store(&stub.pwm_last[channel], (double)duty);
    atomic_fetch_add(&stub.pwm_calls, 1);
    if (channel == 1) {
        long n = atomic_load(&stub.hist_n);
        if (n < STUB_HIST) {
            stub.hist_l[n] = (int)lround(atomic_load(&stub.pwm_last[0]) * 1000.0);
            stub.hist_r[n] = (int)lround((double)duty * 1000.0);
        }
        atomic_store(&stub.hist_n, n + 1);
    }
    return 0;
}

/* ---- encoder ---- */
double enc_get_speed(int e) { (void)e; return atomic_load(&stub.enc_speed); }
long enc_heartbeat(int e)
{
    if (e < 0 || e > 1) return -1;
    return atomic_load(&stub.enc_freeze[e]) ? atomic_load(&stub.enc_frozen[e]) : now_ms() / 10;
}

/* ---- gamepad ---- */
int gp_is_connected(void) { return atomic_load(&stub.pad_conn); }
double gp_get_axis(int a) { return (a < 0 || a >= 8) ? 0.0 : atomic_load(&stub.axis[a]); }
int gp_get_button(int code) { return (code < 0 || code >= 0x300) ? 0 : atomic_load(&stub.btn[code]); }
long gp_heartbeat(void) { return atomic_load(&stub.pad_freeze) ? atomic_load(&stub.pad_frozen) : now_ms() / 10; }
