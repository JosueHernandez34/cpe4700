#include "color_cmd.h"

const char *cc_name(int c) { return c == CC_RED ? "red" : (c == CC_GREEN ? "green" : "none"); }

void cc_init(cc_state_t *s, double thr, int steady)
{
    s->thr = thr; s->steady = steady < 1 ? 1 : steady;
    s->red_n = s->green_n = 0; s->detected = CC_NONE;
}

int cc_is_red(int r, int g, int b)   { return r > 150 && r > 1.5 * g && r > 1.5 * b; }
int cc_is_green(int r, int g, int b) { return g > 150 && g > 1.5 * r && g > 1.5 * b; }

void cc_count(const uint8_t *rgb, size_t pixels, double *red_pct, double *green_pct)
{
    size_t rc = 0, gc = 0;
    for (size_t i = 0; i < pixels; i++) {
        int r = rgb[3 * i], g = rgb[3 * i + 1], b = rgb[3 * i + 2];
        if (cc_is_red(r, g, b)) rc++;
        else if (cc_is_green(r, g, b)) gc++;      /* a pixel cannot be both, the else just saves a test */
    }
    *red_pct   = pixels ? 100.0 * (double)rc / (double)pixels : 0.0;
    *green_pct = pixels ? 100.0 * (double)gc / (double)pixels : 0.0;
}

int cc_step(cc_state_t *s, double red_pct, double green_pct, cc_target_t *t)
{
    int red = red_pct > s->thr, green = green_pct > s->thr;
    s->detected = CC_NONE;
    if (red == green) { s->red_n = s->green_n = 0; return CC_NONE; }      /* neither (keep state) or both (invalid) */
    if (red)   { s->red_n++;   s->green_n = 0; }
    else       { s->green_n++; s->red_n = 0; }
    if (red && s->red_n >= s->steady) {
        t->speed = 0.0; t->turn = 0.0;                                     /* red = stop */
        s->detected = CC_RED;
    } else if (green && s->green_n >= s->steady) {
        t->speed = CC_GREEN_SPEED;                                         /* green = forward, turn untouched (stays 0) */
        s->detected = CC_GREEN;
    }
    return s->detected;
}
