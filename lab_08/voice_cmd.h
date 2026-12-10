#ifndef VOICE_CMD_H
#define VOICE_CMD_H
/* Lab 08: voice command logic. No audio, no hardware: the parser and the target update, testable with fake text. */

enum { VC_NONE = -1, VC_FORWARD, VC_REVERSE, VC_LEFT, VC_RIGHT, VC_FAST, VC_SLOW, VC_STOP, VC_COUNT };

/* Handout targets in controller units. Speed is edges/s (lab_07 SPEED_MAX 2000), steer is -1..+1 with +1 = left. */
#define VC_SPEED_FULL   2000.0
#define VC_FWD          (0.25 * VC_SPEED_FULL)   /* forward  +500 */
#define VC_FAST_ADD     (0.10 * VC_SPEED_FULL)   /* fast adds 200 */
#define VC_TURN         0.20                     /* left +0.20, right -0.20 (handout is the other way round) */

typedef struct { double speed, turn; } vc_target_t;

const char *vc_name(int cmd);
/* Pull the "text" field out of a Vosk result JSON. Returns 0 and fills out, or -1 if there is none. */
int vc_json_field(const char *json, const char *key, char *out, int outlen);
int vc_json_text(const char *json, char *out, int outlen);
/* Exact match against the seven words. Anything else (empty, "[unk]", two words, other case) returns VC_NONE. */
int vc_match(const char *text);
/* Apply a validated command to the target. VC_NONE leaves it alone. */
void vc_apply(vc_target_t *t, int cmd);
#endif
