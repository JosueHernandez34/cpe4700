/* Fake-data test of the Lab 09 color logic. gcc test_color.c color_cmd.c -o test_color && ./test_color */
#include <stdio.h>
#include <string.h>
#include "color_cmd.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

int main(void)
{
    /* pixel criteria */
    CHECK(cc_is_red(200, 50, 50) && !cc_is_red(150, 10, 10) && !cc_is_red(200, 140, 10) && !cc_is_red(255, 255, 255));
    CHECK(cc_is_green(50, 200, 50) && !cc_is_green(10, 150, 10) && !cc_is_green(140, 200, 10) && !cc_is_green(0, 0, 0));
    /* a fake 10-pixel frame: 3 red, 2 green, 5 gray */
    uint8_t img[30]; memset(img, 100, sizeof img);
    for (int i = 0; i < 3; i++) { img[3*i] = 220; img[3*i+1] = 30; img[3*i+2] = 30; }
    for (int i = 3; i < 5; i++) { img[3*i] = 30; img[3*i+1] = 220; img[3*i+2] = 30; }
    double rp, gp; cc_count(img, 10, &rp, &gp);
    CHECK(rp == 30.0 && gp == 20.0);

    cc_state_t s; cc_target_t t = { 123.0, 0.1 };               /* a nonzero start so "nothing changes" is visible */
    cc_init(&s, 10.0, 3);
    /* weak detection (5 %) ignored, state kept */
    for (int i = 0; i < 5; i++) CHECK(cc_step(&s, 5.0, 0.0, &t) == CC_NONE);
    CHECK(t.speed == 123.0 && t.turn == 0.1);
    /* green must last 3 frames: frames 1 and 2 change nothing, frame 3 sets forward */
    CHECK(cc_step(&s, 0.0, 40.0, &t) == CC_NONE && t.speed == 123.0);
    CHECK(cc_step(&s, 0.0, 40.0, &t) == CC_NONE && t.speed == 123.0);
    CHECK(cc_step(&s, 0.0, 40.0, &t) == CC_GREEN && t.speed == CC_GREEN_SPEED && t.turn == 0.1);
    /* no card: previous state kept */
    for (int i = 0; i < 10; i++) CHECK(cc_step(&s, 0.0, 0.0, &t) == CC_NONE);
    CHECK(t.speed == CC_GREEN_SPEED);
    /* a one-frame red blip does not stop the robot, and it resets the run */
    CHECK(cc_step(&s, 30.0, 0.0, &t) == CC_NONE && t.speed == CC_GREEN_SPEED);
    CHECK(cc_step(&s, 0.0, 0.0, &t) == CC_NONE && s.red_n == 0);
    /* both colors at once: invalid, nothing changes, runs reset */
    for (int i = 0; i < 6; i++) CHECK(cc_step(&s, 30.0, 30.0, &t) == CC_NONE && t.speed == CC_GREEN_SPEED);
    /* steady red: stop, speed and turn zero */
    cc_step(&s, 30.0, 0.0, &t); cc_step(&s, 30.0, 0.0, &t);
    CHECK(cc_step(&s, 30.0, 0.0, &t) == CC_RED && t.speed == 0.0 && t.turn == 0.0);
    /* green interrupted by red restarts the count */
    cc_step(&s, 0.0, 40.0, &t); cc_step(&s, 0.0, 40.0, &t); cc_step(&s, 30.0, 0.0, &t);
    CHECK(cc_step(&s, 0.0, 40.0, &t) == CC_NONE && t.speed == 0.0);
    /* exactly at the threshold is not above it */
    cc_init(&s, 10.0, 1);
    CHECK(cc_step(&s, 0.0, 10.0, &t) == CC_NONE && cc_step(&s, 0.0, 10.1, &t) == CC_GREEN);
    /* alternating cards */
    cc_init(&s, 10.0, 2); t.speed = 0;
    for (int k = 0; k < 4; k++) {
        cc_step(&s, 0, 50, &t); CHECK(cc_step(&s, 0, 50, &t) == CC_GREEN && t.speed == CC_GREEN_SPEED);
        cc_step(&s, 50, 0, &t); CHECK(cc_step(&s, 50, 0, &t) == CC_RED && t.speed == 0.0);
    }
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
