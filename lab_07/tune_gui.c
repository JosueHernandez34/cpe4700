/*
 * Tuning window for Lab 07 (GTK4). Runs in the main thread while the control loop runs in its own
 * thread. The only link to the control loop is the atomics in tune_shared.h.
 *
 *  Modes   Free balance: pure pitch PID (Kv is 0), sticks ignored; the robot rolls back and forth as it balances.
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
#include "tune_shared.h"
#include "balance_ctrl.h"
#include "gamepad.h"

#define NPARAM 7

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
static GtkWidget *scroll_win, *lbl_cal;
static int last_cal_seq;
static GtkWidget *lbl_state, *lbl_pitch, *lbl_speed, *lbl_duty, *lbl_run, *lbl_file, *lbl_mode_hint, *lbl_pad, *win;

enum { P_THETA0, P_KP, P_KI, P_KD, P_KV, P_SPEED, P_RUN };

static void on_value(GtkAdjustment *a, gpointer data)
{
    param_t *p = data;
    atomic_store(p->target, gtk_adjustment_get_value(a));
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

static void set_mode_widgets(int mode)
{
    int drive = (mode == MODE_DRIVE);
    for (int c = 0; c < 3; c++) {
        gtk_widget_set_sensitive(row_w[P_KV][c], drive);        /* Kv and the speed value only matter in hold + drive */
        gtk_widget_set_sensitive(row_w[P_SPEED][c], drive);
    }
    gtk_label_set_text(GTK_LABEL(lbl_mode_hint), drive
        ? "Hold + drive: set Kv above 0 for the speed value and the left stick to have any effect. Right stick steers. B zeroes the speed."
        : "Free balance: pure pitch PID, Kv is 0. The robot rolls back and forth as it balances; the sticks are ignored.");
}

static void on_mode(GtkCheckButton *b, gpointer d)
{
    if (!gtk_check_button_get_active(b)) return;
    int mode = GPOINTER_TO_INT(d);
    atomic_store(&T->mode, mode);
    set_mode_widgets(mode);
}

static void on_deadband(GtkCheckButton *b, gpointer d)
{
    (void)d;
    atomic_store(&T->deadband_on, gtk_check_button_get_active(b) ? 1 : 0);
}

static gboolean on_tick(gpointer d)
{
    (void)d;
    static const char *STATE[] = { "WAITING: hold the robot near the balance angle", "ARMED", "LIVE", "TRIPPED",
                                   "IDLE: set the gains, then press Start" };
    static const char *WHY[] = { "", "the run length was reached", "Stop was pressed", "pitch went past the cutoff",
                                 "the robot rested on a block stop", "the log file could not be opened",
                                 "the controller was lost during a hold + drive run" };
    int s = atomic_load(&T->state);
    char buf[260];
    if (s == 2 && atomic_load(&T->run_secs) > 0.0)
        snprintf(buf, sizeof buf, "LIVE: %.1f s left", atomic_load(&T->run_left));
    else if (s == 0)
        snprintf(buf, sizeof buf, "WAITING: hold the robot within %.1f deg of the balance angle (%.1f deg), it is now %+.1f deg off",
                 ARM_BAND_DEG, atomic_load(&T->theta0), atomic_load(&T->pitch) - atomic_load(&T->theta0));
    else
        snprintf(buf, sizeof buf, "%s", STATE[s < 0 || s > 4 ? 4 : s]);
    gtk_label_set_text(GTK_LABEL(lbl_state), buf);
    snprintf(buf, sizeof buf, "Pitch %+.2f deg   target %+.2f deg", atomic_load(&T->pitch), atomic_load(&T->pitch_target));
    gtk_label_set_text(GTK_LABEL(lbl_pitch), buf);
    snprintf(buf, sizeof buf, "Wheel speed %+.0f edges/s   speed command %+.0f", atomic_load(&T->speed), atomic_load(&T->speed_cmd));
    gtk_label_set_text(GTK_LABEL(lbl_speed), buf);
    snprintf(buf, sizeof buf, "Left %+.3f   Right %+.3f", atomic_load(&T->left), atomic_load(&T->right));
    gtk_label_set_text(GTK_LABEL(lbl_duty), buf);
    int why = atomic_load(&T->end_reason);
    int run_no = atomic_load(&T->run_no);
    if (run_no == 0)
        snprintf(buf, sizeof buf, "No run yet");
    else if (s != 4)
        snprintf(buf, sizeof buf, "Run %d in progress", run_no);
    else
        snprintf(buf, sizeof buf, "Run %d ended: %s", run_no, WHY[why < 0 || why > END_PAD_LOST ? 0 : why]);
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
    gtk_label_set_wrap(GTK_LABEL(lbl_cal), TRUE);
    for (GtkWidget **w = (GtkWidget *[]){ lbl_state, lbl_pitch, lbl_speed, lbl_duty, lbl_run, lbl_cal, lbl_pad, lbl_file, NULL }; *w; w++) {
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
    gtk_check_button_set_group(GTK_CHECK_BUTTON(m_drive), GTK_CHECK_BUTTON(m_free));
    int mode0 = atomic_load(&T->mode);
    gtk_check_button_set_active(GTK_CHECK_BUTTON(mode0 == MODE_DRIVE ? m_drive : m_free), TRUE);
    GtkWidget *db = gtk_check_button_new_with_label("Deadband compensation");
    gtk_check_button_set_active(GTK_CHECK_BUTTON(db), atomic_load(&T->deadband_on) ? TRUE : FALSE);
    gtk_widget_set_tooltip_text(db, "Adds 0.06 duty in the direction of the PID output (Lab 04). Off = the PID output goes to the wheels as it is.");
    gtk_box_append(GTK_BOX(mrow), gtk_label_new("Mode:"));
    gtk_box_append(GTK_BOX(mrow), m_free);
    gtk_box_append(GTK_BOX(mrow), m_drive);
    gtk_box_append(GTK_BOX(mrow), db);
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
    g_signal_connect(db, "toggled", G_CALLBACK(on_deadband), NULL);
    set_mode_widgets(mode0);

    /* Run buttons. */
    GtkWidget *row1 = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 8);
    gtk_box_append(GTK_BOX(box), row1);
    GtkWidget *bs = gtk_button_new_with_label("Start run");
    GtkWidget *bx = gtk_button_new_with_label("Stop (motors off)");
    gtk_widget_add_css_class(bs, "suggested-action");
    gtk_widget_add_css_class(bx, "destructive-action");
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
    }
    GtkWidget *bc = gtk_button_new_with_label("Calibrate zero (hold still)");
    gtk_widget_set_tooltip_text(bc, "Hold the robot still at its balance point, no run going. Averages the pitch for 3 s and makes that angle the zero.");
    g_signal_connect(bc, "clicked", G_CALLBACK(on_calibrate), NULL);
    gtk_box_append(GTK_BOX(row1), bc);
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
    P[P_THETA0] = (param_t){ "Balance angle (deg)", "Angle from the saved zero that the robot balances at", &t->theta0, t->theta0_min, t->theta0_max, 0.1, 2, t->d_theta0, NULL };
    P[P_KP]     = (param_t){ "Kp (duty per deg)", "Proportional gain", &t->kp, 0.0, 0.06, 0.001, 4, t->d_kp, NULL };
    P[P_KI]     = (param_t){ "Ki (duty per deg*s)", "Integral gain", &t->ki, 0.0, 0.03, 0.0005, 4, t->d_ki, NULL };
    P[P_KD]     = (param_t){ "Kd (duty per deg/s)", "Derivative gain", &t->kd, 0.0, 0.03, 0.0005, 4, t->d_kd, NULL };
    P[P_KV]     = (param_t){ "Kv (deg per edges/s)", "Speed-to-pitch gain (hold + drive only)", &t->kv, 0.0, 0.005, 0.0001, 4, t->d_kv, NULL };
    P[P_SPEED]  = (param_t){ "Speed value (edges/s)", "Speed the robot holds in hold + drive; the left stick adds to it", &t->speed_value, -SPEED_MAX, SPEED_MAX, 50.0, 0, 0.0, NULL };
    P[P_RUN]    = (param_t){ "Run length (s)", "Seconds of live time per run; 0 = until Stop", &t->run_secs, 0.0, 300.0, 1.0, 0, 10.0, NULL };

    GtkApplication *app = gtk_application_new("edu.cpe4700.lab07", G_APPLICATION_NON_UNIQUE);
    g_signal_connect(app, "activate", G_CALLBACK(activate), NULL);
    int rc = g_application_run(G_APPLICATION(app), 0, NULL);
    g_object_unref(app);
    return rc;
}
