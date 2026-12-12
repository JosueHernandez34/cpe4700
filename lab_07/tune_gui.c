/*
 * Tuning window for Lab 07 (GTK4). Runs in the main thread while the control loop runs in its own
 * thread. The only link to the control loop is the atomics in tune_shared.h.
 *
 *  Modes   Free balance: pitch PID plus the outer speed loop holding speed 0, sticks ignored.
 *          Hold + drive: Kv as set, the speed target is the typed speed value plus the left stick, the right stick steers.
 *  Runs    Start begins a run (a new CSV opens, the robot must be held near the balance angle for 0.5 s before the
 *          motors go live). A run ends when the run length is up (counted from the moment the motors go live),
 *          when Stop is pressed, or when a safety trip happens. The program keeps running; change the gains and
 *          press Start again.
 *  Deadband The Lab 04 deadband compensation can be switched on and off, also while a run is going.
 */
#include <gtk/gtk.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "tune_shared.h"
#include "balance_ctrl.h"
#include "fall_ctrl.h"
#include "recover_ctrl.h"
#include "gamepad.h"

#define NPARAM 50

typedef struct {
    const char *label;
    const char *tip;
    _Atomic double *target;
    double lo, hi, step;
    int digits;
    double def;
    GtkAdjustment *adj;
} param_t;

static tune_t *T;
static param_t P[NPARAM];
static GtkWidget *row_w[NPARAM][3];       /* label, slider and number box of each row */
static GtkWidget *scroll_win, *lbl_cal, *btn_start, *btn_stop, *btn_cal;
static gint64 cal_msg_until_us;           /* how long the top line keeps showing the calibration result */
static int last_cal_seq;
static GtkWidget *m_free_w, *m_drive_w, *m_rec_w, *m_cal_w;
static GtkWidget *free_only_w[8];         /* checkboxes and buttons that belong to Free balance (standstill) only */
static GtkWidget *drive_only_w[4];        /* ... and Hold + drive only */
static GtkWidget *burst_w;                /* Hold + drive and Drive calibrate */
static int n_free_only, n_drive_only, show_all;         /* show_all: the "Show all settings" box, shows every row in every mode */
static GtkWidget *lbl_rec, *lbl_fall, *lbl_state, *lbl_pitch, *lbl_speed, *lbl_duty, *lbl_run, *lbl_file, *lbl_mode_hint, *lbl_pad, *win;

enum { P_THETA0, P_KP, P_KI, P_KD, P_KV, P_KVR, P_DB, P_MAXD, P_SPEED, P_RUN, P_FALLDEG, P_STOPM, P_BRAKEK, P_BRAKEMAX,
       P_RKB, P_RACCEL, P_RLEAD, P_RKDC, P_RDRIVE, P_RDRIVES, P_RKICK, P_MAXLEAN, P_SETDOWN, P_RRETRY,
       P_RKICK_B, P_RKB_B, P_RACCEL_B, P_RLEAD_B, P_RKDC_B,     /* back-wedge get-up values */
       P_KP_D, P_KI_D, P_KD_D, P_KV_D, P_KVR_D,                 /* driving FORWARD gain set */
       P_KP_R, P_KI_R, P_KD_R, P_KV_R, P_KVR_R,                 /* driving BACKWARD gain set */
       P_CALDRIVES,
       P_KP_G, P_KI_G, P_KD_G, P_KV_G, P_KVR_G,                 /* get up and stabilize gain set */
       P_KFF, P_KVTH, P_IRESET, P_IDECAY, P_KVDAMP };                                                 /* speed feedforward, shown in Hold + drive and Drive calibrate */                                           /* drive calibration: seconds per drive */

/* Settings file keys, one per slider (P_SPEED is left out on purpose: a saved speed would drive off at the next start). */
static const char *KEY[NPARAM] = { "theta0", "kp", "ki", "kd", "kv", "kv_range", "deadband_duty", "max_duty", NULL, "run_secs",
                                   "fall_deg", "stop_margin", "brake_mult", "brake_max", "rec_kb", "rec_accel", "rec_lead", "rec_kd_catch",
                                   "rec_drive_speed", "rec_drive_s", "rec_kick", "max_lean", "setdown_deg", "rec_retries",
                                   "rec_kick_b", "rec_kb_b", "rec_accel_b", "rec_lead_b", "rec_kd_catch_b",
                                   "kp_drive", "ki_drive", "kd_drive", "kv_drive", "kv_range_drive",
                                   "kp_drive_back", "ki_drive_back", "kd_drive_back", "kv_drive_back", "kv_range_drive_back", "cal_drive_s",
                                   "kp_recover", "ki_recover", "kd_recover", "kv_recover", "kv_range_recover", "kff", "kv_thresh", "i_reset", "i_decay_s", "kv_damp_rate" };
/* Each back-wedge value and the forward-wedge value it starts from when the settings file has no back value yet. */
/* The driving gains start from the standstill ones the same way. */
static const int BACK_OF[][2] = { { P_RKICK_B, P_RKICK }, { P_RKB_B, P_RKB }, { P_RACCEL_B, P_RACCEL }, { P_RLEAD_B, P_RLEAD }, { P_RKDC_B, P_RKDC },
                                  { P_KP_D, P_KP }, { P_KI_D, P_KI }, { P_KD_D, P_KD }, { P_KV_D, P_KV }, { P_KVR_D, P_KVR },
                                  { P_KP_R, P_KP_D }, { P_KI_R, P_KI_D }, { P_KD_R, P_KD_D }, { P_KV_R, P_KV_D }, { P_KVR_R, P_KVR_D },
                                  { P_KP_G, P_KP }, { P_KI_G, P_KI }, { P_KD_G, P_KD }, { P_KV_G, P_KV }, { P_KVR_G, P_KVR } };
static int dirty;              /* something changed: on_tick writes the settings file */

/* Load the saved settings into the shared values (before the widgets are made, so they start there). Unknown keys and
 * out-of-range values are ignored, so an old or hand-edited file cannot break anything. */
static void load_settings(void)
{
    FILE *f = fopen(T->settings_path, "r");
    if (!f) { printf("No saved window settings yet (%s): built-in defaults.\n", T->settings_path); return; }
    char k[64]; double v; int n = 0, seen[NPARAM] = { 0 };
    while (fscanf(f, "%63s %lf", k, &v) == 2) {
        if (!strcmp(k, "mode")) { if (v >= 0 && v <= MODE_CALDRIVE) { atomic_store(&T->mode, (int)v); n++; } continue; }
        if (!strcmp(k, "deadband_on")) { atomic_store(&T->deadband_on, v != 0); n++; continue; }
        if (!strcmp(k, "fall_on")) { atomic_store(&T->fall_on, v != 0); n++; continue; }
        if (!strcmp(k, "brake_on")) { atomic_store(&T->brake_on, v != 0); n++; continue; }
        if (!strcmp(k, "getup_burst")) { atomic_store(&T->getup_burst, v != 0); n++; continue; }
        if (!strcmp(k, "cal_stage")) { if (v >= 1 && v <= 3) { atomic_store(&T->cal_stage, (int)v); n++; } continue; }
        if (!strcmp(k, "cal_wind_fwd")) { if (v >= 0.3 && v <= 4.0) { atomic_store(&T->wind_f, v); n++; } continue; }
        if (!strcmp(k, "cal_wind_back")) { if (v >= 0.3 && v <= 4.0) { atomic_store(&T->wind_b, v); n++; } continue; }
        if (!strcmp(k, "cal_learn")) { atomic_store(&T->cal_learn, v != 0); n++; continue; }
        if (!strcmp(k, "drive_brake")) { atomic_store(&T->drive_brake, v != 0); n++; continue; }
        for (int i = 0; i < NPARAM; i++)
            if (KEY[i] && !strcmp(k, KEY[i]) && v >= P[i].lo && v <= P[i].hi) { atomic_store(P[i].target, v); n++; seen[i] = 1; }
    }
    fclose(f);
    for (size_t j = 0; j < sizeof BACK_OF / sizeof BACK_OF[0]; j++)     /* no back-wedge value saved yet: start from the forward one */
        if (!seen[BACK_OF[j][0]]) atomic_store(P[BACK_OF[j][0]].target, atomic_load(P[BACK_OF[j][1]].target));
    printf("Window settings loaded from %s (%d values).\n", T->settings_path, n);
}

static void save_settings(void)
{
    char tmp[540];
    snprintf(tmp, sizeof tmp, "%s.tmp", T->settings_path);
    FILE *f = fopen(tmp, "w");
    if (!f) { perror(tmp); return; }
    for (int i = 0; i < NPARAM; i++) if (KEY[i]) fprintf(f, "%s %.6g\n", KEY[i], atomic_load(P[i].target));
    fprintf(f, "mode %d\ndeadband_on %d\nfall_on %d\nbrake_on %d\ndrive_brake %d\ngetup_burst %d\ncal_learn %d\ncal_stage %d\ncal_wind_fwd %.2f\ncal_wind_back %.2f\n", atomic_load(&T->mode), atomic_load(&T->deadband_on),
            atomic_load(&T->fall_on), atomic_load(&T->brake_on), atomic_load(&T->drive_brake), atomic_load(&T->getup_burst), atomic_load(&T->cal_learn),
            atomic_load(&T->cal_stage), atomic_load(&T->wind_f), atomic_load(&T->wind_b));
    if (fclose(f) == 0) rename(tmp, T->settings_path);
}

static void on_value(GtkAdjustment *a, gpointer data)
{
    param_t *p = data;
    atomic_store(p->target, gtk_adjustment_get_value(a));
    dirty = 1;
}

/* The mouse wheel must never change a slider or a number box. A scroll over one of them is caught here (before the
 * widget sees it) and used to scroll the panel instead. Keyboard and dragging still work. */
static gboolean on_scroll_guard(GtkEventControllerScroll *c, double dx, double dy, gpointer d)
{
    (void)c; (void)dx; (void)d;
    GtkAdjustment *a = gtk_scrolled_window_get_vadjustment(GTK_SCROLLED_WINDOW(scroll_win));
    double v = gtk_adjustment_get_value(a) + dy * 40.0;
    double lo = gtk_adjustment_get_lower(a), hi = gtk_adjustment_get_upper(a) - gtk_adjustment_get_page_size(a);
    gtk_adjustment_set_value(a, v < lo ? lo : (v > hi ? (hi < lo ? lo : hi) : v));
    return TRUE;
}

static void guard_scroll(GtkWidget *w)
{
    GtkEventController *c = gtk_event_controller_scroll_new(GTK_EVENT_CONTROLLER_SCROLL_VERTICAL);
    gtk_event_controller_set_propagation_phase(c, GTK_PHASE_CAPTURE);
    g_signal_connect(c, "scroll", G_CALLBACK(on_scroll_guard), NULL);
    gtk_widget_add_controller(w, c);
}

/* Zero calibration: hold the robot still at its balance point, no run in progress. The loop averages the pitch for
 * 3 s, saves it as the new zero and applies it at once. */
static void on_calibrate(GtkButton *b, gpointer d)
{
    (void)b; (void)d;
    atomic_store(&T->calib_req, 1);
}

static void on_start(GtkButton *b, gpointer d) { (void)b; (void)d; atomic_store(&T->start_req, 1); }
static void on_stop(GtkButton *b, gpointer d)  { (void)b; (void)d; atomic_store(&T->stop_req, 1); }

static void on_reset(GtkButton *b, gpointer d)
{
    (void)b; (void)d;
    for (int i = 0; i < NPARAM; i++) gtk_adjustment_set_value(P[i].adj, P[i].def);
}

/* The handout's build-up: P only, then P + D, then P + D + I. Kp, the angle and Kv are left as they are. */
static void on_preset(GtkButton *b, gpointer d)
{
    (void)b;
    int step = GPOINTER_TO_INT(d);        /* 0 = P only, 1 = P + D, 2 = P + D + I */
    gtk_adjustment_set_value(P[P_KD].adj, step >= 1 ? P[P_KD].def : 0.0);
    gtk_adjustment_set_value(P[P_KI].adj, step >= 2 ? P[P_KI].def : 0.0);
}

/* Manual controller detect: restart the reader with a fresh scan of /dev/input (this also drops any fixed device
 * path given on the command line). The reader also retries by itself every 0.5 s, so this mostly forces a rescan
 * right now. The control loop only reads atomics from the reader, so it is not held up. */
static void on_detect(GtkButton *b, gpointer d)
{
    (void)b; (void)d;
    gtk_label_set_text(GTK_LABEL(lbl_pad), "Controller: searching...");
    gp_cleanup();
    gp_init(NULL);
}

static void on_quit(GtkButton *b, gpointer d)
{
    (void)b; (void)d;
    atomic_store(&T->quit, 1);
    gtk_window_close(GTK_WINDOW(win));
}

/* Which mode shows which row (Josue 12/7): each mode shows only what is tuned in it. Free balance (standstill) has the
 * balance and fall-guard values; by Wedge recover and Hold + drive those are calibrated, so they are hidden there (they
 * still apply). The "Show all settings" box brings every row back in any mode. */
enum { SHOW_F = 1, SHOW_D = 2, SHOW_R = 4, SHOW_C = 8 };   /* C: Drive calibrate */
static int row_modes(int p)
{
    switch (p) {
    case P_SPEED: return SHOW_D;
    case P_KV: case P_KVR: return SHOW_F | SHOW_D;      /* standstill outer loop: Free balance, and Hold + drive (it applies there inside the threshold) */
    case P_KVTH: return SHOW_D;
    case P_KFF: return SHOW_D | SHOW_C;               /* speed feedforward: a driving value */
    case P_SETDOWN: return SHOW_C;
    case P_KP_D: case P_KI_D: case P_KD_D: case P_KV_D: case P_KVR_D:
    case P_KP_R: case P_KI_R: case P_KD_R: case P_KV_R: case P_KVR_R: return SHOW_D | SHOW_R | SHOW_C;   /* driving sets: Hold + drive needs them */
    case P_KP: case P_KI: case P_KD: return SHOW_F | SHOW_D;                                             /* standstill PID: Free balance and Hold + drive */
    case P_IRESET: case P_IDECAY: case P_KVDAMP: return SHOW_F | SHOW_D;
    case P_KP_G: case P_KI_G: case P_KD_G: case P_KV_G: case P_KVR_G: return SHOW_R | SHOW_C;
    case P_RRETRY: return SHOW_R | SHOW_C;
    case P_RDRIVE: return SHOW_R | SHOW_C;            /* drive speed: also the calibration drive speed */
    case P_CALDRIVES: return SHOW_C;
    case P_MAXLEAN: return SHOW_F | SHOW_C;           /* the wedge threshold the calibration checks */
    case P_RKB: case P_RACCEL: case P_RLEAD: case P_RKDC: case P_RKICK: case P_RDRIVES:
    case P_RKICK_B: case P_RKB_B: case P_RACCEL_B: case P_RLEAD_B: case P_RKDC_B: return SHOW_R;
    default: return SHOW_F;   /* balance angle, Kp, Ki, Kd, Kv, speed loop limit, deadband, PWM ceiling, run length, fall guard + brake */
    }
}

static void set_mode_widgets(int mode)
{
    int drive = (mode == MODE_DRIVE), rec = (mode == MODE_RECOVER), cal = (mode == MODE_CALDRIVE);
    int bit = drive ? SHOW_D : (rec ? SHOW_R : (cal ? SHOW_C : SHOW_F));
    for (int p = 0; p < NPARAM; p++)
        for (int c = 0; c < 3; c++) gtk_widget_set_visible(row_w[p][c], show_all || (row_modes(p) & bit));
    for (int i = 0; i < n_free_only; i++) gtk_widget_set_visible(free_only_w[i], show_all || bit == SHOW_F);
    for (int i = 0; i < n_drive_only; i++) gtk_widget_set_visible(drive_only_w[i], show_all || bit == SHOW_D);
    if (burst_w) gtk_widget_set_visible(burst_w, show_all || bit == SHOW_C);
    gtk_label_set_text(GTK_LABEL(lbl_mode_hint), cal
        ? "Drive calibrate: set the robot still on either wedge and press Start. With no get-up burst, it drives straight off the wedge, AWAY from it, for the drive time "
          "(falls ignored meanwhile), stops, sets down slowly on the wedge it drove toward, and repeats the other way. After each drive it checks "
          "whether the pitch reached Max lean: if so it changes that direction's driving gains (fast swings: Kp down, Kd up; otherwise Kp up). "
          "A direction is done after 2 clean drives in a row; it stops when both are done. B pauses (sets down), A resumes. You can change values meanwhile."
        : rec
        ? "Wedge recover: set the robot down still on a wedge, press Start. After a countdown it bursts up, is caught with heavy damping, balances, drives away from its wedge, holds, and stops. Any fall: brake + off."
        : drive
        ? "Hold + drive (controller): A with no run starts one. On a wedge, A gets it up (burst, catch, settle). Upright, the left stick drives (needs Kv above 0), "
          "the right stick steers, A brakes to a standstill, B leans it onto the nearest wedge and parks it. A fall brakes and parks it on its wedge: "
          "the run goes on, press A to get up. Held upright by hand it arms as usual. Runs until Stop (run length ignored). Plus held 1 s quits."
        : "Free balance: the speed loop (Kv) holds the wheels at speed 0 by leaning the target against any rolling; the sticks are ignored.");
}

static void on_mode(GtkCheckButton *b, gpointer d)
{
    if (!gtk_check_button_get_active(b)) return;
    int mode = GPOINTER_TO_INT(d);
    atomic_store(&T->mode, mode);
    set_mode_widgets(mode);
    dirty = 1;
}

static void on_show_all(GtkCheckButton *b, gpointer d)
{
    (void)d;
    show_all = gtk_check_button_get_active(b) ? 1 : 0;
    set_mode_widgets(atomic_load(&T->mode));
}

static void on_fall_on(GtkCheckButton *b, gpointer d)
{
    (void)d;
    atomic_store(&T->fall_on, gtk_check_button_get_active(b) ? 1 : 0);
    dirty = 1;
}

static void on_drive_brake(GtkCheckButton *b, gpointer d)
{
    (void)d;
    atomic_store(&T->drive_brake, gtk_check_button_get_active(b) ? 1 : 0);
    dirty = 1;
}

static void on_getup_burst(GtkCheckButton *b, gpointer d)
{
    (void)d;
    atomic_store(&T->getup_burst, gtk_check_button_get_active(b) ? 1 : 0);
    dirty = 1;
}

static void on_brake_on(GtkCheckButton *b, gpointer d)
{
    (void)d;
    atomic_store(&T->brake_on, gtk_check_button_get_active(b) ? 1 : 0);
    dirty = 1;
}

static void on_deadband(GtkCheckButton *b, gpointer d)
{
    (void)d;
    atomic_store(&T->deadband_on, gtk_check_button_get_active(b) ? 1 : 0);
    dirty = 1;
}

static gboolean on_tick(gpointer d)
{
    (void)d;
    static const char *STATE[] = { "WAITING: hold the robot near the balance angle", "ARMED", "LIVE", "TRIPPED",
                                   "IDLE: set the gains, then press Start", "FALL: braking the wheels to zero speed", "RECOVER" };
    static const char *WHY[] = { "", "the run length was reached", "Stop was pressed", "pitch went past the cutoff",
                                 "the robot rested on a block stop", "the log file could not be opened",
                                 "the controller was lost during a hold + drive run", "fall detected: braked and motors off",
                                 "recovered: got up, drove away from the wedge and held balance" };
    int s = atomic_load(&T->state);
    char buf[260];
    { static int last_stage = -1; static double lw_f = -1, lw_b = -1;     /* the calibration moved on or learned a slow-down time: save */
      int st = atomic_load(&T->cal_stage); double wf = atomic_load(&T->wind_f), wb = atomic_load(&T->wind_b);
      if (st != last_stage || wf != lw_f || wb != lw_b) { if (last_stage != -1) dirty = 1; last_stage = st; lw_f = wf; lw_b = wb; } }
    if (dirty) { dirty = 0; save_settings(); }
    if (s == 2 && atomic_load(&T->run_secs) > 0.0)
        snprintf(buf, sizeof buf, "LIVE: %.1f s left", atomic_load(&T->run_left));
    else if (s == 0)
        snprintf(buf, sizeof buf, "WAITING: hold the robot within %.1f deg of the balance angle (%.1f deg), it is now %+.1f deg off",
                 ARM_BAND_DEG, atomic_load(&T->theta0), atomic_load(&T->pitch) - atomic_load(&T->theta0));
    else if (s == 6 && atomic_load(&T->mode) == MODE_DRIVE) {
        int ph = atomic_load(&T->rec_phase);
        const char *h = ph == RP_PARKED   ? "PARKED (motors off): A gets it up from a wedge, or hold it upright to arm" :
                        ph == RP_PICKUP   ? "GETTING UP: burst" :
                        ph == RP_CATCH    ? "GETTING UP: catching the swing" :
                        ph == RP_SETTLE   ? "UP: settling (sticks in a moment)" :
                        ph == RP_DRIVE    ? "DRIVING: sticks drive, A brakes, B sets down" :
                        ph == RP_SETDOWN  ? "SETTING DOWN on the nearest wedge" :
                        ph == RP_BRAKING  ? "BRAKING, then parked" : "?";
        snprintf(buf, sizeof buf, "%s   (pickups %d, got up %d, automatic retries left %d)", h, atomic_load(&T->rec_pickups), atomic_load(&T->rec_good),
                 atomic_load(&T->rec_tries_left));
    } else if (s == 6) {
        int ph = atomic_load(&T->rec_phase), sd = atomic_load(&T->rec_side);
        static const char *HELP[] = { "WAIT: set the robot down, still, on a wedge (more than 3 deg from the balance angle). Motors off",
                                      "COUNTDOWN: hands off", "PICKUP: burst", "CATCH: damping the swing", "SETTLE: balancing, waiting to be steady",
                                      "DRIVE: driving away from the wedge", "HOLD: holding balance", "BRAKING", "DONE" };
        snprintf(buf, sizeof buf, "RECOVER %s%s   (retries used %d, left %d)", HELP[ph < 0 || ph > RP_DONE ? 0 : ph],
                 sd == 0 ? "" : (sd < 0 ? " (started on the BACK wedge)" : " (started on the FORWARD wedge)"),
                 atomic_load(&T->rec_n_retries), atomic_load(&T->rec_tries_left));
    } else
        snprintf(buf, sizeof buf, "%s", STATE[s < 0 || s > 6 ? 4 : s]);
    gtk_label_set_text(GTK_LABEL(lbl_state), buf);
    {   /* the loop may switch the mode (A on the controller starts a hold + drive run) */
        int m = atomic_load(&T->mode);
        GtkWidget *want = m == MODE_RECOVER ? m_rec_w : (m == MODE_DRIVE ? m_drive_w : (m == MODE_CALDRIVE ? m_cal_w : m_free_w));
        if (want && !gtk_check_button_get_active(GTK_CHECK_BUTTON(want))) gtk_check_button_set_active(GTK_CHECK_BUTTON(want), TRUE);
    }
    {   /* calibration status goes on the top line, next to the pitch, so it is seen without scrolling to the button */
        int cs0 = atomic_load(&T->calib_state);
        static int prev_cs = -1;
        if (prev_cs == CAL_SAMPLING && cs0 != CAL_SAMPLING) cal_msg_until_us = g_get_monotonic_time() + 6 * G_USEC_PER_SEC;
        prev_cs = cs0;
        char cal[120] = "";
        if (cs0 == CAL_SAMPLING)
            snprintf(cal, sizeof cal, "CALIBRATING: keep still, %.1f s left   |   ", atomic_load(&T->calib_left));
        else if (g_get_monotonic_time() < cal_msg_until_us)
            snprintf(cal, sizeof cal, cs0 == CAL_DONE ? "ZERO CALIBRATED (%+.3f deg)   |   " : "CALIBRATION FAILED, zero unchanged   |   ", atomic_load(&T->calib_zero));
        snprintf(buf, sizeof buf, "%sPitch %+.2f deg   target %+.2f deg", cal, atomic_load(&T->pitch), atomic_load(&T->pitch_target));
        gtk_label_set_text(GTK_LABEL(lbl_pitch), buf);
        /* button colours: Start is green while a run is on, Stop is red while no run is on, Calibrate is orange while sampling */
        int running = (s != 4);
        if (btn_start) { if (running) gtk_widget_add_css_class(btn_start, "run-on"); else gtk_widget_remove_css_class(btn_start, "run-on"); }
        if (btn_stop)  { if (!running) gtk_widget_add_css_class(btn_stop, "stop-on"); else gtk_widget_remove_css_class(btn_stop, "stop-on"); }
        if (btn_cal)   { if (cs0 == CAL_SAMPLING) gtk_widget_add_css_class(btn_cal, "cal-on"); else gtk_widget_remove_css_class(btn_cal, "cal-on"); }
    }
    snprintf(buf, sizeof buf, "Wheel speed %+.0f edges/s   speed command %+.0f", atomic_load(&T->speed), atomic_load(&T->speed_cmd));
    gtk_label_set_text(GTK_LABEL(lbl_speed), buf);
    snprintf(buf, sizeof buf, "Left %+.3f   Right %+.3f   |   integral %+.2f deg*s   Kv factor %.2f", atomic_load(&T->left), atomic_load(&T->right),
             atomic_load(&T->integral_now), atomic_load(&T->kv_scale_now));
    gtk_label_set_text(GTK_LABEL(lbl_duty), buf);
    if (atomic_load(&T->fall_n) == 0)
        snprintf(buf, sizeof buf, "Fall guard: %s (speed loop lean limit in force %.1f deg). No fall yet.", atomic_load(&T->fall_on) ? "ON" : "OFF", atomic_load(&T->kv_range_used));
    else
        snprintf(buf, sizeof buf, "Fall guard: %s. Last fall #%d: %s at pitch %+.2f (%+.2f from the balance angle), %+.0f deg/s; brake %s in %.0f ms, wheel turned %.0f edges",
                 atomic_load(&T->fall_on) ? "ON" : "OFF", atomic_load(&T->fall_n), fall_reason_name(atomic_load(&T->fall_reason)),
                 atomic_load(&T->fall_pitch), atomic_load(&T->fall_dev), atomic_load(&T->fall_rate),
                 fall_brake_name(atomic_load(&T->fall_brake_end)), atomic_load(&T->fall_brake_ms), atomic_load(&T->fall_travel));
    gtk_label_set_text(GTK_LABEL(lbl_fall), buf);
    if (atomic_load(&T->mode) == MODE_RECOVER) {
        int sd = atomic_load(&T->rec_side);
        snprintf(buf, sizeof buf, "Recover: %s wedge, rest pitch %+.2f. Handover: %.0f deg/s toward balance at %.1f deg to go. Furthest past balance %.1f deg.",
                 sd == 0 ? "no" : (sd < 0 ? "back" : "forward"), atomic_load(&T->rec_rest), atomic_load(&T->rec_ho_rate), atomic_load(&T->rec_ho_dist), atomic_load(&T->rec_reach));
    } else if (atomic_load(&T->mode) == MODE_CALDRIVE) {
        int lr = atomic_load(&T->cal_last_res);
        char last[160] = "no drive judged yet";
        if (lr >= 0)
            snprintf(last, sizeof last, "last drive %s: touched %d times, swings %.1f/s, peak %.1f deg -> %s",
                     atomic_load(&T->cal_last_dir) > 0 ? "forward" : "back", atomic_load(&T->cal_last_hits), atomic_load(&T->cal_last_hz),
                     atomic_load(&T->cal_last_peak), cal_result_name(lr));
        snprintf(buf, sizeof buf, "Calibrate: driving forward %d/%d clean%s, driving back %d/%d clean%s. %d drives; %s.",
                 atomic_load(&T->cal_clean[1]), CAL_CLEAN_NEEDED, atomic_load(&T->cal_done[1]) ? " (DONE)" : "",
                 atomic_load(&T->cal_clean[0]), CAL_CLEAN_NEEDED, atomic_load(&T->cal_done[0]) ? " (DONE)" : "",
                 atomic_load(&T->cal_cycles), last);
    } else {
        buf[0] = '\0';
    }
    gtk_label_set_text(GTK_LABEL(lbl_rec), buf);
    for (int i = 0; i < NPARAM; i++) {                 /* values the loop changed (drive calibration): show them */
        double v = atomic_load(P[i].target);
        if (P[i].adj && fabs(gtk_adjustment_get_value(P[i].adj) - v) > 1e-9) gtk_adjustment_set_value(P[i].adj, v);
    }
    int why = atomic_load(&T->end_reason);
    int run_no = atomic_load(&T->run_no);
    if (run_no == 0)
        snprintf(buf, sizeof buf, "No run yet");
    else if (s != 4)
        snprintf(buf, sizeof buf, "Run %d in progress", run_no);
    else
        snprintf(buf, sizeof buf, "Run %d ended: %s", run_no, WHY[why < 0 || why > END_RECOVER ? 0 : why]);
    gtk_label_set_text(GTK_LABEL(lbl_run), buf);
    {
        int cs = atomic_load(&T->calib_state);
        if (atomic_load(&T->calib_seq) != last_cal_seq) {       /* a calibration finished: the balance angle is now 0 */
            last_cal_seq = atomic_load(&T->calib_seq);
            gtk_adjustment_set_value(P[P_THETA0].adj, 0.0);
        }
        if (cs == CAL_SAMPLING)
            snprintf(buf, sizeof buf, "Zero calibration: keep the robot still... %.1f s", atomic_load(&T->calib_left));
        else if (cs == CAL_DONE)
            snprintf(buf, sizeof buf, "Zero calibrated: %+.3f deg (raw IMU). Balance angle set to 0.", atomic_load(&T->calib_zero));
        else if (cs == CAL_MOVED)
            snprintf(buf, sizeof buf, "Calibration failed: the robot moved. Zero unchanged (%+.3f deg).", atomic_load(&T->calib_zero));
        else if (cs == CAL_REFUSED)
            snprintf(buf, sizeof buf, "Calibration refused: stop the run first. Zero is %+.3f deg.", atomic_load(&T->calib_zero));
        else
            snprintf(buf, sizeof buf, "Zero: %+.3f deg (raw IMU). Hold the robot at its balance point and press Calibrate zero to change it.",
                     atomic_load(&T->calib_zero));
        gtk_label_set_text(GTK_LABEL(lbl_cal), buf);
    }
    gtk_label_set_text(GTK_LABEL(lbl_pad), gp_is_connected() ? "Controller: connected" : "Controller: not connected (press Detect controller after plugging it in)");
    snprintf(buf, sizeof buf, "Log: %s", T->log_buf[atomic_load(&T->log_idx)]);
    gtk_label_set_text(GTK_LABEL(lbl_file), buf);
    if (atomic_load(&T->done)) {
        if (T->err) {
            snprintf(buf, sizeof buf, "STOPPED: %s", T->err);
            gtk_label_set_text(GTK_LABEL(lbl_state), buf);
        }
        return G_SOURCE_REMOVE;
    }
    return G_SOURCE_CONTINUE;
}

static void activate(GtkApplication *app, gpointer d)
{
    (void)d;
    win = gtk_application_window_new(app);
    gtk_window_set_title(GTK_WINDOW(win), "Lab 07 balance tuning");
    gtk_window_set_default_size(GTK_WINDOW(win), 640, 560);

    GtkWidget *box = gtk_box_new(GTK_ORIENTATION_VERTICAL, 8);
    gtk_widget_set_margin_start(box, 12); gtk_widget_set_margin_end(box, 12);
    gtk_widget_set_margin_top(box, 12);   gtk_widget_set_margin_bottom(box, 12);
    /* The whole panel scrolls, so every control stays reachable on a small screen or a small window. */
    GtkWidget *scroll = gtk_scrolled_window_new();
    gtk_scrolled_window_set_policy(GTK_SCROLLED_WINDOW(scroll), GTK_POLICY_AUTOMATIC, GTK_POLICY_AUTOMATIC);
    gtk_scrolled_window_set_propagate_natural_height(GTK_SCROLLED_WINDOW(scroll), FALSE);
    gtk_scrolled_window_set_propagate_natural_width(GTK_SCROLLED_WINDOW(scroll), FALSE);
    gtk_widget_set_vexpand(scroll, TRUE);
    gtk_scrolled_window_set_child(GTK_SCROLLED_WINDOW(scroll), box);
    gtk_window_set_child(GTK_WINDOW(win), scroll);
    scroll_win = scroll;

    lbl_state = gtk_label_new("");
    lbl_pitch = gtk_label_new("");
    lbl_speed = gtk_label_new("");
    lbl_duty  = gtk_label_new("");
    lbl_run   = gtk_label_new("");
    lbl_file  = gtk_label_new("");
    lbl_pad   = gtk_label_new("");
    lbl_cal   = gtk_label_new("");
    lbl_fall  = gtk_label_new("");
    lbl_rec   = gtk_label_new("");
    gtk_label_set_wrap(GTK_LABEL(lbl_rec), TRUE);
    gtk_label_set_wrap(GTK_LABEL(lbl_cal), TRUE);
    gtk_label_set_wrap(GTK_LABEL(lbl_fall), TRUE);
    for (GtkWidget **w = (GtkWidget *[]){ lbl_state, lbl_pitch, lbl_speed, lbl_duty, lbl_run, lbl_fall, lbl_rec, lbl_cal, lbl_pad, lbl_file, NULL }; *w; w++) {
        gtk_widget_set_halign(*w, GTK_ALIGN_START);
        gtk_box_append(GTK_BOX(box), *w);
    }
    PangoAttrList *al = pango_attr_list_new();
    pango_attr_list_insert(al, pango_attr_weight_new(PANGO_WEIGHT_BOLD));
    gtk_label_set_attributes(GTK_LABEL(lbl_state), al);
    pango_attr_list_unref(al);

    /* Mode and deadband. */
    GtkWidget *mrow = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 12);
    gtk_box_append(GTK_BOX(box), mrow);
    GtkWidget *m_free  = gtk_check_button_new_with_label("Free balance");
    GtkWidget *m_drive = gtk_check_button_new_with_label("Hold + drive");
    GtkWidget *m_rec   = gtk_check_button_new_with_label("Wedge recover");
    GtkWidget *m_cal   = gtk_check_button_new_with_label("Drive calibrate");
    gtk_check_button_set_group(GTK_CHECK_BUTTON(m_drive), GTK_CHECK_BUTTON(m_free));
    gtk_check_button_set_group(GTK_CHECK_BUTTON(m_rec), GTK_CHECK_BUTTON(m_free));
    gtk_check_button_set_group(GTK_CHECK_BUTTON(m_cal), GTK_CHECK_BUTTON(m_free));
    m_free_w = m_free; m_drive_w = m_drive; m_rec_w = m_rec; m_cal_w = m_cal;
    gtk_widget_set_tooltip_text(m_rec, "Set the robot down still on either wedge and press Start: it gets up, drives away from the wedge it started on, holds balance, and stops. The fall guard is always on in this mode.");
    int mode0 = atomic_load(&T->mode);
    gtk_check_button_set_active(GTK_CHECK_BUTTON(mode0 == MODE_RECOVER ? m_rec : (mode0 == MODE_DRIVE ? m_drive : (mode0 == MODE_CALDRIVE ? m_cal : m_free))), TRUE);
    GtkWidget *db = gtk_check_button_new_with_label("Deadband compensation");
    gtk_check_button_set_active(GTK_CHECK_BUTTON(db), atomic_load(&T->deadband_on) ? TRUE : FALSE);
    gtk_widget_set_tooltip_text(db, "Adds 0.06 duty in the direction of the PID output (Lab 04). Off = the PID output goes to the wheels as it is.");
    gtk_box_append(GTK_BOX(mrow), gtk_label_new("Mode:"));
    gtk_box_append(GTK_BOX(mrow), m_free);
    gtk_box_append(GTK_BOX(mrow), m_drive);
    gtk_box_append(GTK_BOX(mrow), m_rec);
    gtk_box_append(GTK_BOX(mrow), m_cal);
    gtk_box_append(GTK_BOX(mrow), db);
    GtkWidget *sa = gtk_check_button_new_with_label("Show all settings");
    gtk_widget_set_tooltip_text(sa, "Off: each mode shows only its own settings (balance and fall guard in Free balance, get-up in Wedge recover, "
                                    "speed and set-down in Hold + drive). On: every setting in every mode.");
    gtk_box_append(GTK_BOX(mrow), sa);
    g_signal_connect(sa, "toggled", G_CALLBACK(on_show_all), NULL);
    GtkWidget *frow = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 12);
    gtk_box_append(GTK_BOX(box), frow);
    GtkWidget *fg = gtk_check_button_new_with_label("Fall guard");
    gtk_check_button_set_active(GTK_CHECK_BUTTON(fg), atomic_load(&T->fall_on) ? TRUE : FALSE);
    gtk_widget_set_tooltip_text(fg, "On: the balance PID only runs near the balance angle. Past the fall angle, near a wedge, at the duty ceiling, or with the wheels running away, "
                                    "the PID is dropped, the wheels are braked to zero speed, the motors go off and the run ends. Off: the bare PID, as before.");
    GtkWidget *bk = gtk_check_button_new_with_label("Brake after a fall (off = coast)");
    gtk_check_button_set_active(GTK_CHECK_BUTTON(bk), atomic_load(&T->brake_on) ? TRUE : FALSE);
    gtk_box_append(GTK_BOX(frow), fg);
    gtk_box_append(GTK_BOX(frow), bk);
    free_only_w[n_free_only++] = db;
    free_only_w[n_free_only++] = frow;
    GtkWidget *dbk = gtk_check_button_new_with_label("Brake and park on a fall");
    gtk_check_button_set_active(GTK_CHECK_BUTTON(dbk), atomic_load(&T->drive_brake) ? TRUE : FALSE);
    gtk_widget_set_tooltip_text(dbk, "Hold + drive. On: a fall brakes the wheels and parks it on its wedge (A gets it up). "
                                     "Off: falls are ignored and the balance PID keeps driving, also on a wedge, so you can drive it off with the sticks. "
                                     "The safety cutoff and a bad IMU reading still stop the motors. B (set down) and a failed get-up still brake.");
    g_signal_connect(dbk, "toggled", G_CALLBACK(on_drive_brake), NULL);
    gtk_box_append(GTK_BOX(box), dbk);
    drive_only_w[n_drive_only++] = dbk;
    burst_w = gtk_check_button_new_with_label("Get up with a burst first (Wedge recover's get-up)");
    gtk_check_button_set_active(GTK_CHECK_BUTTON(burst_w), atomic_load(&T->getup_burst) ? TRUE : FALSE);
    gtk_widget_set_tooltip_text(burst_w, "Hold + drive and Drive calibrate. Off (default): no get-up stage; on a wedge the balance PID simply drives it off "
                                         "(calibrate: away from the wedge; Hold + drive: with the sticks, up within 3 s or it parks). "
                                         "On: the burst, catch and settle from Wedge recover run first.");
    g_signal_connect(burst_w, "toggled", G_CALLBACK(on_getup_burst), NULL);
    gtk_box_append(GTK_BOX(box), burst_w);
    g_signal_connect(fg, "toggled", G_CALLBACK(on_fall_on), NULL);
    g_signal_connect(bk, "toggled", G_CALLBACK(on_brake_on), NULL);
    lbl_mode_hint = gtk_label_new("");
    gtk_widget_set_halign(lbl_mode_hint, GTK_ALIGN_START);
    gtk_label_set_wrap(GTK_LABEL(lbl_mode_hint), TRUE);
    gtk_box_append(GTK_BOX(box), lbl_mode_hint);

    GtkWidget *grid = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(grid), 6);
    gtk_grid_set_column_spacing(GTK_GRID(grid), 10);
    gtk_box_append(GTK_BOX(box), grid);
    for (int i = 0; i < NPARAM; i++) {
        param_t *p = &P[i];
        double now = atomic_load(p->target);
        p->adj = gtk_adjustment_new(now, p->lo, p->hi, p->step, p->step * 10, 0);
        GtkWidget *name = gtk_label_new(p->label);
        gtk_widget_set_halign(name, GTK_ALIGN_START);
        gtk_widget_set_tooltip_text(name, p->tip);
        GtkWidget *scale = gtk_scale_new(GTK_ORIENTATION_HORIZONTAL, p->adj);
        gtk_scale_set_draw_value(GTK_SCALE(scale), FALSE);
        if (i == P_RRETRY) gtk_range_set_round_digits(GTK_RANGE(scale), 0);   /* whole retries only */
        if (i == P_THETA0) {                                 /* the balance angle moves in exact 0.1 deg steps, slider and number box alike */
            gtk_range_set_round_digits(GTK_RANGE(scale), 1);
            gtk_scale_add_mark(GTK_SCALE(scale), 0.0, GTK_POS_BOTTOM, "0");
        }
        gtk_widget_set_hexpand(scale, TRUE);
        GtkWidget *spin = gtk_spin_button_new(p->adj, p->step, p->digits);
        guard_scroll(scale);
        guard_scroll(spin);
        gtk_grid_attach(GTK_GRID(grid), name, 0, i, 1, 1);
        gtk_grid_attach(GTK_GRID(grid), scale, 1, i, 1, 1);
        gtk_grid_attach(GTK_GRID(grid), spin, 2, i, 1, 1);
        row_w[i][0] = name; row_w[i][1] = scale; row_w[i][2] = spin;
        g_signal_connect(p->adj, "value-changed", G_CALLBACK(on_value), p);
    }
    g_signal_connect(m_free,  "toggled", G_CALLBACK(on_mode), GINT_TO_POINTER(MODE_FREE));
    g_signal_connect(m_drive, "toggled", G_CALLBACK(on_mode), GINT_TO_POINTER(MODE_DRIVE));
    g_signal_connect(m_rec, "toggled", G_CALLBACK(on_mode), GINT_TO_POINTER(MODE_RECOVER));
    g_signal_connect(m_cal, "toggled", G_CALLBACK(on_mode), GINT_TO_POINTER(MODE_CALDRIVE));
    g_signal_connect(db, "toggled", G_CALLBACK(on_deadband), NULL);

    /* Run buttons. */
    GtkWidget *row1 = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_box_append(GTK_BOX(box), row1);
    GtkWidget *bs = gtk_button_new_with_label("Start run");
    GtkWidget *bx = gtk_button_new_with_label("Stop (motors off)");
    btn_start = bs; btn_stop = bx;
    {
        GtkCssProvider *css = gtk_css_provider_new();
        gtk_css_provider_load_from_data(css,
            "button.run-on  { background: #1e9e3a; color: white; font-weight: bold; }"
            "button.stop-on { background: #c62828; color: white; font-weight: bold; }"
            "button.cal-on  { background: #ef8f00; color: white; font-weight: bold; }", -1);
        gtk_style_context_add_provider_for_display(gdk_display_get_default(), GTK_STYLE_PROVIDER(css), GTK_STYLE_PROVIDER_PRIORITY_APPLICATION);
        g_object_unref(css);
    }
    g_signal_connect(bs, "clicked", G_CALLBACK(on_start), NULL);
    g_signal_connect(bx, "clicked", G_CALLBACK(on_stop), NULL);
    gtk_box_append(GTK_BOX(row1), bs);
    gtk_box_append(GTK_BOX(row1), bx);

    /* Gain presets and housekeeping. */
    GtkWidget *row2 = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_box_append(GTK_BOX(box), row2);
    const char *names[] = { "P only", "P + D", "P + D + I" };
    for (int i = 0; i < 3; i++) {
        GtkWidget *b = gtk_button_new_with_label(names[i]);
        g_signal_connect(b, "clicked", G_CALLBACK(on_preset), GINT_TO_POINTER(i));
        gtk_box_append(GTK_BOX(row2), b);
        free_only_w[n_free_only++] = b;
    }
    GtkWidget *bc = gtk_button_new_with_label("Calibrate zero (hold still)");
    gtk_widget_set_tooltip_text(bc, "Hold the robot still at its balance point, no run going. Averages the pitch for 3 s and makes that angle the zero.");
    btn_cal = bc;
    g_signal_connect(bc, "clicked", G_CALLBACK(on_calibrate), NULL);
    gtk_box_append(GTK_BOX(row1), bc);
    free_only_w[n_free_only++] = bc;
    GtkWidget *bd = gtk_button_new_with_label("Detect controller");
    g_signal_connect(bd, "clicked", G_CALLBACK(on_detect), NULL);
    gtk_box_append(GTK_BOX(row2), bd);
    GtkWidget *br = gtk_button_new_with_label("Reset to defaults");
    GtkWidget *bq = gtk_button_new_with_label("Quit");
    g_signal_connect(br, "clicked", G_CALLBACK(on_reset), NULL);
    g_signal_connect(bq, "clicked", G_CALLBACK(on_quit), NULL);
    gtk_box_append(GTK_BOX(row2), br);
    gtk_box_append(GTK_BOX(row2), bq);

    GtkWidget *hint = gtk_label_new("Changes apply immediately, also during a run, and are written to the *_changes.csv. "
                                    "Start opens a new CSV; the motors go live after the robot is held near the balance angle for 0.5 s. "
                                    "Run length 0 = until Stop.");
    gtk_widget_set_halign(hint, GTK_ALIGN_START);
    gtk_label_set_wrap(GTK_LABEL(hint), TRUE);
    gtk_box_append(GTK_BOX(box), hint);

    set_mode_widgets(mode0);
    g_timeout_add(100, on_tick, NULL);
    gtk_window_present(GTK_WINDOW(win));
}

int tune_gui_available(void)
{
    return gtk_init_check();
}

int tune_gui_run(tune_t *t)
{
    T = t;
    P[P_THETA0] = (param_t){ "Balance angle (deg)", "Angle from the saved zero that the robot balances at", &t->theta0, t->theta0_min, t->theta0_max, 0.1, 1, t->d_theta0, NULL };
    P[P_KP]     = (param_t){ "Standstill Kp (duty per deg)", "Proportional gain while no speed is commanded (the driving set is in Hold + drive)", &t->kp, 0.0, 0.2, 0.0005, 4, t->d_kp, NULL };
    P[P_KI]     = (param_t){ "Standstill Ki (duty per deg*s)", "Integral gain while no speed is commanded", &t->ki, 0.0, 0.2, 0.0005, 4, t->d_ki, NULL };
    P[P_KD]     = (param_t){ "Standstill Kd (duty per deg/s)", "Derivative gain while no speed is commanded", &t->kd, -0.03, 0.03, 0.0005, 4, t->d_kd, NULL };
    P[P_KV]     = (param_t){ "Standstill Kv (deg per edges/s)", "Outer speed loop while no speed is commanded: the pitch target leans against any rolling to hold speed 0", &t->kv, 0.0, 0.005, 0.0001, 4, t->d_kv, NULL };
    P[P_KVR]    = (param_t){ "Standstill speed loop limit (deg)", "Outer speed loop, standstill: the pitch target can move this far from the balance angle to slow the robot down", &t->kv_range, 0.5, 6.0, 0.1, 1, t->d_kv_range, NULL };
    P[P_DB]     = (param_t){ "Deadband duty", "Duty added by the deadband compensation (Lab 04 value 0.06); the checkbox switches it on and off", &t->deadband_duty, 0.0, 0.15, 0.005, 3, t->d_deadband, NULL };
    P[P_MAXD]   = (param_t){ "PWM ceiling (duty)", "Largest duty either wheel is given. Default 0.60; the handout limit is 0.75, above that is your own risk (max 0.9)", &t->max_duty, 0.1, 0.9, 0.01, 2, t->d_max_duty, NULL };
    P[P_SPEED]  = (param_t){ "Full-stick speed (edges/s)", "Hold + drive: the speed at full left stick. 0 = the maximum (2000). The robot sits still until you connect the controller and move the stick", &t->speed_value, 0.0, SPEED_MAX, 50.0, 0, 0.0, NULL };
    P[P_RUN]    = (param_t){ "Run length (s)", "Seconds of live time per run; 0 = until Stop", &t->run_secs, 0.0, 300.0, 1.0, 0, 60.0, NULL };

    P[P_FALLDEG]  = (param_t){ "Fall angle (deg from target)", "Fall guard: a fall is declared when the pitch is this far from the pitch TARGET (the balance angle plus the lean the speed loop asks for while driving). "
                                 "A tilt that is already swinging back is let off up to 2 deg more", &t->fall_deg, 2.5, 14.0, 0.1, 1, t->d_fall_deg, NULL };
    P[P_MAXLEAN]  = (param_t){ "Max lean (deg from balance)", "Fall guard: a fall whatever the target once the pitch is this far from the balance angle. With the wedges on keep it "
                                 "under where they touch (about 4.2 back, 5.0 forward); with them off raise it. The speed loop limit is cut to 1.5 deg inside it. 0 = off",
                               &t->max_lean, 0.0, 14.0, 0.1, 1, t->d_max_lean, NULL };
    P[P_SETDOWN]  = (param_t){ "Set-down lean (deg)", "Hold + drive, B: leans toward the nearest wedge until this far from the balance angle, then brakes and lets it tip onto the wedge",
                               &t->setdown_deg, 1.0, 8.0, 0.1, 1, t->d_setdown_deg, NULL };
    P[P_STOPM]    = (param_t){ "Wedge margin (deg)", "Fall guard: a fall is also declared this many degrees before the recorded wedge/stop angle", &t->stop_margin, 0.0, 6.0, 0.1, 1, t->d_stop_margin, NULL };
    P[P_BRAKEK]   = (param_t){ "Brake strength (x hold duty)", "Brake duty = this x (wheel speed / Km): 1 would just hold the speed, above 1 slows the wheels down", &t->brake_mult, 0.2, 4.0, 0.1, 1, t->d_brake_mult, NULL };
    P[P_BRAKEMAX] = (param_t){ "Brake limit (duty)", "Largest duty the brake may use", &t->brake_max, 0.05, 0.75, 0.01, 2, t->d_brake_max, NULL };

    P[P_RKICK]   = (param_t){ "Fwd wedge: burst minimum (duty)", "Recover, FORWARD wedge (the back wedge has its own row below): the burst never starts weaker than this. Lower = gentler pickup (too low and it will not lift: NO_LIFT). Also limited by the PWM ceiling above", &t->rec_kick, 0.05, 0.60, 0.01, 2, t->d_rec_kick, NULL };
    P[P_RKB]     = (param_t){ "Fwd wedge: burst (duty per deg)", "Recover, FORWARD wedge: burst duty = this x degrees still to go (at least 0.30). 12/5 tests: 0.059-0.065", &t->rec_kb, 0.02, 0.12, 0.005, 3, t->d_rec_kb, NULL };
    P[P_RACCEL]  = (param_t){ "Fwd wedge: brake authority (deg/s^2)", "Recover, FORWARD wedge: how hard the catch can slow the swing. The burst ends when rate^2 / (2 x this) says it would stop at balance. Lower = lets go earlier (if it never lifts, raise it; if it overshoots, lower it)", &t->rec_accel, 300.0, 8000.0, 100.0, 0, t->d_rec_accel, NULL };
    P[P_RLEAD]   = (param_t){ "Fwd wedge: handover lead (deg)", "Recover, FORWARD wedge: let go when the PREDICTED stop point is within this many degrees of the balance angle (measured from the balance angle, not from the wedge). Higher = earlier handover", &t->rec_lead, -2.0, 6.0, 0.1, 1, t->d_rec_lead, NULL };
    P[P_RKDC]    = (param_t){ "Fwd wedge: catch Kd (duty per deg/s)", "Recover, FORWARD wedge: damping while catching (the normal Kd is ~0.0005). Ramps back to the Kd above over 0.3 s", &t->rec_kdc, 0.0, 0.015, 0.0005, 4, t->d_rec_kdc, NULL };
    P[P_RDRIVE]  = (param_t){ "Drive speed (edges/s)", "Recover and Drive calibrate: speed command away from the starting wedge", &t->rec_drive_speed, 0.0, SPEED_MAX, 50.0, 0, t->d_rec_drive_speed, NULL };
    P[P_RDRIVES] = (param_t){ "Drive time (s)", "Recover: how long it drives before holding balance. 0 = no drive: it gets up, settles and holds still", &t->rec_drive_s, 0.0, 15.0, 0.5, 1, t->d_rec_drive_s, NULL };
    P[P_RRETRY]  = (param_t){ "Get-up retries", "If a get-up fails or it falls back onto a wedge, it tries again by itself up to this many times per get-up you start "
                              "(Start in Wedge recover, A in drive mode). B (set down) cancels them", &t->rec_retries, 0.0, 5.0, 1.0, 0, t->d_rec_retries, NULL };
    /* Back wedge: the same five get-up values, used when it starts on the back wedge (about 11 deg from balance, the forward one about 5). */
    P[P_RKICK_B] = (param_t){ "Back wedge: burst minimum (duty)", "Recover, BACK wedge: the burst never starts weaker than this", &t->rec_kick_b, 0.05, 0.60, 0.01, 2, t->d_rec_kick_b, NULL };
    P[P_RKB_B]   = (param_t){ "Back wedge: burst (duty per deg)", "Recover, BACK wedge: burst duty = this x degrees still to go", &t->rec_kb_b, 0.02, 0.12, 0.005, 3, t->d_rec_kb_b, NULL };
    P[P_RACCEL_B]= (param_t){ "Back wedge: brake authority (deg/s^2)", "Recover, BACK wedge: the burst ends when rate^2 / (2 x this) says it would stop at balance. Lower = lets go earlier", &t->rec_accel_b, 300.0, 8000.0, 100.0, 0, t->d_rec_accel_b, NULL };
    P[P_RLEAD_B] = (param_t){ "Back wedge: handover lead (deg)", "Recover, BACK wedge: let go when the PREDICTED stop point is within this many degrees of the balance angle "
                              "(measured from the balance angle, not from the wedge). Higher = earlier handover", &t->rec_lead_b, -2.0, 6.0, 0.1, 1, t->d_rec_lead_b, NULL };
    P[P_RKDC_B]  = (param_t){ "Back wedge: catch Kd (duty per deg/s)", "Recover, BACK wedge: damping while catching. Ramps back to the normal Kd over 0.3 s", &t->rec_kdc_b, 0.0, 0.015, 0.0005, 4, t->d_rec_kdc_b, NULL };

    const char *blend = "Used while a speed is commanded (stick or speed value); fades in from the standstill value over the first 300 edges/s of command. ";
    static char tkp[300], tki[300], tkd[300], tkv[300], tkr[300];
    snprintf(tkp, sizeof tkp, "%sInner loop: duty per degree of lean", blend);
    snprintf(tki, sizeof tki, "%sInner loop: integral gain", blend);
    snprintf(tkd, sizeof tkd, "%sInner loop: derivative gain", blend);
    snprintf(tkv, sizeof tkv, "%sOuter loop: how far the pitch target leans per edges/s of speed error", blend);
    snprintf(tkr, sizeof tkr, "%sOuter loop: the most the pitch target may lean from the balance angle", blend);
    P[P_KP_D]  = (param_t){ "Driving fwd Kp (duty per deg)", tkp, &t->kp_d, 0.0, 0.2, 0.0005, 4, t->d_kp_d, NULL };
    P[P_KI_D]  = (param_t){ "Driving fwd Ki (duty per deg*s)", tki, &t->ki_d, 0.0, 0.2, 0.0005, 4, t->d_ki_d, NULL };
    P[P_KD_D]  = (param_t){ "Driving fwd Kd (duty per deg/s)", tkd, &t->kd_d, -0.03, 0.03, 0.0005, 4, t->d_kd_d, NULL };
    P[P_KV_D]  = (param_t){ "Driving fwd Kv (deg per edges/s)", tkv, &t->kv_d, 0.0, 0.005, 0.0001, 4, t->d_kv_d, NULL };
    P[P_KVR_D] = (param_t){ "Driving fwd speed loop limit (deg)", tkr, &t->kv_range_d, 0.5, 6.0, 0.1, 1, t->d_kv_range_d, NULL };
    /* The same five while driving BACKWARD (speed command below 0). Start as copies of the forward set. */
    P[P_KP_R]  = (param_t){ "Driving back Kp (duty per deg)", tkp, &t->kp_r, 0.0, 0.2, 0.0005, 4, t->d_kp_d, NULL };
    P[P_KI_R]  = (param_t){ "Driving back Ki (duty per deg*s)", tki, &t->ki_r, 0.0, 0.2, 0.0005, 4, t->d_ki_d, NULL };
    P[P_KD_R]  = (param_t){ "Driving back Kd (duty per deg/s)", tkd, &t->kd_r, -0.03, 0.03, 0.0005, 4, t->d_kd_d, NULL };
    P[P_KV_R]  = (param_t){ "Driving back Kv (deg per edges/s)", tkv, &t->kv_r, 0.0, 0.005, 0.0001, 4, t->d_kv_d, NULL };
    P[P_KVR_R] = (param_t){ "Driving back speed loop limit (deg)", tkr, &t->kv_range_r, 0.5, 6.0, 0.1, 1, t->d_kv_range_d, NULL };
    const char *grec = "Used while it gets up off a wedge and stabilizes (Drive calibrate; Hold + drive while getting up), with no speed commanded. The standstill set above is only for sitting still with no commands. ";
    char gkp[400], gki[400], gkd[400], gkv[400], gkr[400];
    snprintf(gkp, sizeof gkp, "%sDuty per degree of pitch error", grec);
    snprintf(gki, sizeof gki, "%sDuty per degree-second of pitch error", grec);
    snprintf(gkd, sizeof gkd, "%sDuty per degree/second of pitch rate (damping)", grec);
    snprintf(gkv, sizeof gkv, "%sOuter loop: how far the pitch target leans per edges/s of speed error", grec);
    snprintf(gkr, sizeof gkr, "%sOuter loop: the most the pitch target may lean from the balance angle", grec);
    P[P_KP_G]  = (param_t){ "Get-up Kp (duty per deg)", gkp, &t->kp_g, 0.0, 0.2, 0.0005, 4, t->d_kp_g, NULL };
    P[P_KI_G]  = (param_t){ "Get-up Ki (duty per deg*s)", gki, &t->ki_g, 0.0, 0.2, 0.0005, 4, t->d_ki_g, NULL };
    P[P_KD_G]  = (param_t){ "Get-up Kd (duty per deg/s)", gkd, &t->kd_g, -0.03, 0.03, 0.0005, 4, t->d_kd_g, NULL };
    P[P_KV_G]  = (param_t){ "Get-up Kv (deg per edges/s)", gkv, &t->kv_g, 0.0, 0.005, 0.0001, 4, t->d_kv_g, NULL };
    P[P_KVR_G] = (param_t){ "Get-up speed loop limit (deg)", gkr, &t->kv_range_g, 0.5, 6.0, 0.1, 1, t->d_kv_range_d, NULL };
    P[P_KVTH] = (param_t){ "Standstill outer-loop threshold (edges/s)", "Hold + drive: while the speed command is BELOW this, the Standstill Kv and speed loop limit are used; at or above it, the Driving fwd/back Kv and limit take over (a hard switch). 0 = always the driving ones",
                           &t->kv_thresh, 0.0, SPEED_MAX, 10.0, 0, t->d_kv_thresh, NULL };
    P[P_IRESET] = (param_t){ "Integral ceiling (deg*s)", "How big the accumulated pitch error (the integral, deg*s) may get. Past it, it is pulled back: straight to 0 when the decay time below is 0, otherwise bled off slowly. 0 = no ceiling here. (The integral is already capped at 0.15 / Ki, so a ceiling above that never triggers)",
                             &t->i_reset, 0.0, 10.0, 0.1, 1, t->d_i_reset, NULL };
    P[P_IDECAY] = (param_t){ "Integral decay time (s)", "Used while the integral is above the ceiling: it bleeds off exponentially with this time constant instead of being set to 0. Longer = gentler. 0 = set straight to 0",
                             &t->i_decay_s, 0.0, 5.0, 0.05, 2, t->d_i_decay_s, NULL };
    P[P_KVDAMP] = (param_t){ "Kv damping: oscillation rate (deg/s)", "Turns the speed loop (Kv) down while the robot is rocking. Uses the smoothed size of the pitch rate (0.5 s smoothing): Kv is full at or below this value, and falls to 0 at twice it. 0 = off. The window shows the rate and the Kv factor in the duty line",
                             &t->kv_damp_rate, 0.0, 100.0, 1.0, 0, t->d_kv_damp_rate, NULL };
    P[P_KFF] = (param_t){ "Speed feedforward (duty per edges/s)", "Adds this much duty per edges/s of MEASURED wheel speed to the PID output (forward speed adds forward duty). It pays part of the motor back-EMF while rolling so the pitch loop does not have to lean and sag. 0 = off. Used only while driving (fades in with the speed command, like the driving gains) or when the pitch is more than 1 deg off the balance angle (full at 2 deg); NOT while sitting still. Keep it under 0.00016 (1/Km) or the wheels run away; try about 0.00005 first",
                          &t->kff, 0.0, KFF_MAX, 0.00001, 5, t->d_kff, NULL };
    P[P_CALDRIVES] = (param_t){ "Calibrate drive time (s)", "Drive calibrate: how long it actually DRIVES in the committed direction, counted from takeoff after it has got up and stabilized (1 to 20 s; default 5). The get-up, the settling and the stop after the drive are not part of it",
                                &t->cal_drive_s, 1.0, 20.0, 0.5, 1, t->d_cal_drive_s, NULL };

    load_settings();

    GtkApplication *app = gtk_application_new("edu.cpe4700.lab07", G_APPLICATION_NON_UNIQUE);
    g_signal_connect(app, "activate", G_CALLBACK(activate), NULL);
    int rc = g_application_run(G_APPLICATION(app), 0, NULL);
    g_object_unref(app);
    return rc;
}
