#define _POSIX_C_SOURCE 200809L
/* Lab 09 camera thread. Based on the course example simple_camera_process_red.c: same pipeline (fixed exposure and gain so colors stay
 * steady, 1920x1080 at 30 fps, a display branch and a 960x540 RGB branch into an appsink). The callback runs on GStreamer's thread
 * once per frame (about 33 ms): it counts red and green pixels, runs the command logic and publishes the result. */
#include "camera_thread.h"
#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>

static color_shared_t *shared;
static cc_state_t cs;
static cc_target_t tgt;
static GMainLoop *loop;
static GstElement *pipeline;
static pthread_t tid;
static int started;

static GstFlowReturn new_sample(GstAppSink *sink, gpointer user)
{
    (void)user;
    GstSample *sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_ERROR;
    GstBuffer *buf = gst_sample_get_buffer(sample);
    GstMapInfo map;
    if (!gst_buffer_map(buf, &map, GST_MAP_READ)) { gst_sample_unref(sample); return GST_FLOW_ERROR; }
    double rp, gp;
    cc_count(map.data, map.size / 3, &rp, &gp);
    {   /* frame averages: appsink format is RGB, so bytes go R,G,B per pixel */
        unsigned long sr = 0, sg = 0, sb = 0; gsize n = map.size / 3;
        for (gsize i = 0; i < n; i++) { sr += map.data[3 * i]; sg += map.data[3 * i + 1]; sb += map.data[3 * i + 2]; }
        if (n) { atomic_store(&shared->avg_r, (double)sr / n); atomic_store(&shared->avg_g, (double)sg / n); atomic_store(&shared->avg_b, (double)sb / n); }
    }
    gst_buffer_unmap(buf, &map);
    gst_sample_unref(sample);
    /* a pad stop button may have zeroed the shared target: start from what the loop is using, then apply this frame's card */
    tgt.speed = atomic_load(&shared->speed); tgt.turn = atomic_load(&shared->turn);
    int det = cc_step(&cs, rp, gp, &tgt);
    atomic_store(&shared->red_pct, rp); atomic_store(&shared->green_pct, gp);
    if (det != CC_NONE) { atomic_store(&shared->speed, tgt.speed); atomic_store(&shared->turn, tgt.turn); }
    atomic_store(&shared->detected, det);
    atomic_fetch_add(&shared->frames, 1);
    return GST_FLOW_OK;
}

static gboolean bus_call(GstBus *bus, GstMessage *msg, gpointer data)
{
    (void)bus;
    if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_EOS) g_main_loop_quit((GMainLoop *)data);
    else if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
        GError *e = NULL; gchar *dbg = NULL;
        gst_message_parse_error(msg, &e, &dbg);
        fprintf(stderr, "camera: ERROR: %s\n", e->message);
        g_error_free(e); g_free(dbg);
        g_main_loop_quit((GMainLoop *)data);
    }
    return TRUE;
}

static gboolean check_quit(gpointer data)
{
    if (atomic_load(&shared->quit)) { g_main_loop_quit((GMainLoop *)data); return FALSE; }
    return TRUE;
}

static void *run(void *arg)
{
    (void)arg;
    g_main_loop_run(loop);
    gst_element_set_state(pipeline, GST_STATE_NULL);
    return NULL;
}

int camera_start(color_shared_t *sh, double thr, int steady, int sensor, int display)
{
    char desc[1400];
    GError *err = NULL;
    shared = sh;
    cc_init(&cs, thr, steady);
    gst_init(NULL, NULL);
    snprintf(desc, sizeof desc,
        "nvarguscamerasrc sensor-id=%d wbmode=0 exposuretimerange=\"10000000 10000000\" gainrange=\"1 1\" ! "
        "video/x-raw(memory:NVMM),width=1920,height=1080,framerate=30/1 ! tee name=t "
        "t. ! queue ! nvvidconv ! video/x-raw(memory:NVMM),width=960,height=540 ! %s "
        "t. ! queue ! nvvidconv ! video/x-raw,width=960,height=540,format=BGRx ! videoconvert ! video/x-raw,format=RGB ! "
        "appsink name=sink emit-signals=true max-buffers=1 drop=true",
        sensor, display ? "nv3dsink sync=false" : "fakesink sync=false");
    pipeline = gst_parse_launch(desc, &err);
    if (err || !pipeline) { fprintf(stderr, "camera: pipeline error: %s\n", err ? err->message : "?"); return -1; }
    GstElement *sink = gst_bin_get_by_name(GST_BIN(pipeline), "sink");
    if (!sink) return -1;
    g_signal_connect(sink, "new-sample", G_CALLBACK(new_sample), NULL);
    gst_object_unref(sink);
    loop = g_main_loop_new(NULL, FALSE);
    GstBus *bus = gst_element_get_bus(pipeline);
    gst_bus_add_watch(bus, bus_call, loop);
    gst_object_unref(bus);
    g_timeout_add(100, check_quit, loop);
    if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) { fprintf(stderr, "camera: cannot start the camera\n"); return -1; }
    if (pthread_create(&tid, NULL, run, NULL) != 0) return -1;
    started = 1;
    return 0;
}

void camera_stop(void)
{
    if (!started) return;
    atomic_store(&shared->quit, 1);
    pthread_join(tid, NULL);
    gst_object_unref(pipeline);
    g_main_loop_unref(loop);
    started = 0;
}
