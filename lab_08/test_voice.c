/* Fake-input test of the Lab 08 command logic. gcc test_voice.c voice_cmd.c -o test_voice && ./test_voice */
#include <stdio.h>
#include <math.h>
#include "voice_cmd.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int say(vc_target_t *t, const char *json)
{
    char txt[64];
    if (vc_json_text(json, txt, sizeof txt)) return VC_NONE;
    int c = vc_match(txt);
    vc_apply(t, c);
    return c;
}

int main(void)
{
    vc_target_t t = {0, 0};
    CHECK(say(&t, "{ \"text\" : \"forward\" }") == VC_FORWARD && t.speed == 500);
    CHECK(say(&t, "{ \"text\" : \"fast\" }") == VC_FAST && t.speed == 700);
    CHECK(say(&t, "{ \"text\" : \"slow\" }") == VC_SLOW && t.speed == 350);
    CHECK(say(&t, "{ \"text\" : \"left\" }") == VC_LEFT && t.turn > 0);
    CHECK(say(&t, "{ \"text\" : \"right\" }") == VC_RIGHT && t.turn < 0);
    CHECK(say(&t, "{ \"text\" : \"reverse\" }") == VC_REVERSE && t.speed == -500);
    CHECK(say(&t, "{ \"text\" : \"fast\" }") == VC_FAST && t.speed == -700);
    CHECK(say(&t, "{ \"text\" : \"stop\" }") == VC_STOP && t.speed == 0 && t.turn == 0);
    /* unknown, empty, partial, wrong case, two words, broken JSON: no change, no command */
    vc_target_t k = { 123.0, 0.1 };
    const char *bad[] = { "{ \"text\" : \"\" }", "{ \"text\" : \"[unk]\" }", "{ \"text\" : \"forwards\" }",
                          "{ \"text\" : \"Forward\" }", "{ \"text\" : \"go forward\" }", "{ \"partial\" : \"stop\" }",
                          "{ \"text\" : \"stop", "", "garbage" };
    for (unsigned i = 0; i < sizeof bad / sizeof *bad; i++) {
        CHECK(say(&k, bad[i]) == VC_NONE);
        CHECK(k.speed == 123.0 && k.turn == 0.1);
    }
    /* clamp */
    t = (vc_target_t){ 1900, 0 };
    vc_apply(&t, VC_FAST); CHECK(t.speed == VC_SPEED_FULL);
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails != 0;
}
