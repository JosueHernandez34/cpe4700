#ifndef VOICE_THREAD_H
#define VOICE_THREAD_H
#include <stdatomic.h>
#include "voice_cmd.h"
/* Shared target, written by the speech thread (and the gamepad), read by the 20 ms controller loop with plain atomic loads. */
typedef struct {
    _Atomic double speed;      /* edges/s */
    _Atomic double turn;       /* -1..+1, +1 = left */
    _Atomic int    last_cmd;   /* VC_* of the newest accepted word, VC_NONE before any */
    _Atomic unsigned seq;      /* counts accepted words */
    _Atomic int    quit;
} voice_shared_t;

/* Start the speech thread: Vosk (model dir), grammar of the seven words, ALSA "default" capture. Returns 0 or -1. */
int  voice_start(voice_shared_t *sh, const char *model_dir);
void voice_stop(void);
#endif
