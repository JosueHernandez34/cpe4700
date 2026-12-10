#include "voice_cmd.h"
#include <stdio.h>
#include <string.h>

static const char *names[VC_COUNT] = { "forward", "reverse", "left", "right", "fast", "slow", "stop" };

const char *vc_name(int cmd) { return (cmd >= 0 && cmd < VC_COUNT) ? names[cmd] : ""; }

int vc_json_field(const char *json, const char *key, char *out, int outlen)
{
    const char *p;
    int n = 0;
    if (!json || !out || outlen < 1) return -1;
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    p = strstr(json, pat);
    if (!p) return -1;
    p += strlen(pat);
    while (*p == ' ' || *p == ':') p++;
    if (*p != '"') return -1;
    p++;
    while (*p && *p != '"' && n < outlen - 1) out[n++] = *p++;
    if (*p != '"') return -1;     /* cut off */
    out[n] = 0;
    return 0;
}

int vc_match(const char *text)
{
    if (!text) return VC_NONE;
    for (int i = 0; i < VC_COUNT; i++)
        if (strcmp(text, names[i]) == 0) return i;
    return VC_NONE;
}

void vc_apply(vc_target_t *t, int cmd)
{
    switch (cmd) {
    case VC_FORWARD: t->speed = VC_FWD;  break;
    case VC_REVERSE: t->speed = -VC_FWD; break;
    case VC_LEFT:    t->turn = VC_TURN;  break;
    case VC_RIGHT:   t->turn = -VC_TURN; break;
    case VC_FAST:    t->speed += (t->speed < 0.0 ? -VC_FAST_ADD : VC_FAST_ADD); break;  /* faster in the same direction */
    case VC_SLOW:    t->speed *= 0.5; t->turn *= 0.5; break;
    case VC_STOP:    t->speed = 0.0; t->turn = 0.0; break;
    default: break;
    }
    if (t->speed >  VC_SPEED_FULL) t->speed =  VC_SPEED_FULL;
    if (t->speed < -VC_SPEED_FULL) t->speed = -VC_SPEED_FULL;
}

int vc_json_text(const char *json, char *out, int outlen) { return vc_json_field(json, "text", out, outlen); }
