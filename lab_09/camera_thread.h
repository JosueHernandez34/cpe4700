#ifndef CAMERA_THREAD_H
#define CAMERA_THREAD_H
#include <stdatomic.h>
#include "color_cmd.h"
/* Shared target, written by the camera thread (and the gamepad stop), read by the 20 ms controller loop with plain atomic loads. */
typedef struct {
    _Atomic double speed;      /* edges/s */
    _Atomic double turn;       /* -1..+1, +1 = left */
    _Atomic double red_pct;    /* newest frame */
    _Atomic double green_pct;
    _Atomic double avg_r, avg_g, avg_b;   /* mean 0..255 of every pixel of the newest frame (for the report's RGB plot) */
    _Atomic int    detected;   /* CC_* confirmed on the newest frame (CC_NONE when no steady valid card) */
    _Atomic unsigned frames;   /* counts processed frames */
    _Atomic int    quit;
} color_shared_t;

/* Start the camera: GStreamer pipeline, live video if display is nonzero, color logic on every frame.
 * thr = percent threshold, steady = frames in a row, sensor = IMX219 sensor-id. Returns 0 or -1. */
int  camera_start(color_shared_t *sh, double thr, int steady, int sensor, int display);
void camera_stop(void);
#endif
