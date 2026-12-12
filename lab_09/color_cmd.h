#ifndef COLOR_CMD_H
#define COLOR_CMD_H
/* Lab 09: color-card command logic. No camera, no hardware: pixel counting and the command processor, testable with fake data. */
#include <stddef.h>
#include <stdint.h>

enum { CC_NONE = 0, CC_RED, CC_GREEN };

/* Handout targets in controller units. Speed is edges/s (lab_07 SPEED_MAX 2000), turn -1..+1 with +1 = left.
 * Green = 0.25 of full speed, the same forward value as Lab 08 and the handout example. */
#define CC_SPEED_FULL   2000.0
#define CC_GREEN_SPEED  (0.25 * CC_SPEED_FULL)

typedef struct { double speed, turn; } cc_target_t;

typedef struct {
    double thr;        /* percent of pixels a color must exceed to count (student-chosen, no default) */
    int steady;        /* frames in a row a valid detection must last before the target changes */
    int red_n, green_n;/* current run lengths */
    int detected;      /* CC_* confirmed this frame (CC_NONE if weak, both, neither or not steady yet) */
} cc_state_t;

void cc_init(cc_state_t *s, double thr, int steady);
/* Handout pixel criteria: channel above 150 and above 1.5 times each of the other two. */
int  cc_is_red(int r, int g, int b);
int  cc_is_green(int r, int g, int b);
/* Count red and green pixels of an RGB frame (3 bytes per pixel), return the percentages. */
void cc_count(const uint8_t *rgb, size_t pixels, double *red_pct, double *green_pct);
/* One frame of command processing. Both colors or neither: nothing changes and the run lengths reset.
 * Only a color that stays valid for `steady` frames in a row updates the target. Returns the confirmed color. */
int  cc_step(cc_state_t *s, double red_pct, double green_pct, cc_target_t *t);
const char *cc_name(int c);
#endif
