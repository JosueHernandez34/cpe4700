#define _POSIX_C_SOURCE 200809L
#include "voice_thread.h"
#include <alsa/asoundlib.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "vosk_api.h"

#define RATE 16000
#define FRAMES 2048     /* 128 ms per read */

static const char grammar[] = "[\"forward\", \"reverse\", \"left\", \"right\", \"fast\", \"slow\", \"stop\", \"[unk]\"]";
static pthread_t tid;
static voice_shared_t *shared;
static char model_path[512];

/* Audible feedback for a validated word only (never the raw recognizer text). Trailing & so it never blocks. */
static void say_back(int cmd)
{
    char cmdline[160];
    snprintf(cmdline, sizeof cmdline, "spd-say -w -r -20 %s >/dev/null 2>&1 &", vc_name(cmd));
    if (system(cmdline) != 0) { /* feedback is best effort */ }
}

static void *run(void *arg)
{
    (void)arg;
    short buf[FRAMES];
    snd_pcm_t *cap = NULL;
    VoskModel *model = vosk_model_new(model_path);
    VoskRecognizer *rec = model ? vosk_recognizer_new_grm(model, (float)RATE, grammar) : NULL;
    if (!rec) { fprintf(stderr, "voice: cannot load Vosk model %s\n", model_path); goto out; }
    if (snd_pcm_open(&cap, "default", SND_PCM_STREAM_CAPTURE, 0) < 0 ||
        snd_pcm_set_params(cap, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED, 1, RATE, 1, 200000) < 0) {
        fprintf(stderr, "voice: cannot open the microphone\n"); goto out;
    }
    while (!atomic_load(&shared->quit)) {
        snd_pcm_sframes_t n = snd_pcm_readi(cap, buf, FRAMES);
        if (n < 0) { snd_pcm_recover(cap, (int)n, 1); continue; }
        if (n == 0) continue;
        if (vosk_recognizer_accept_waveform(rec, (const char *)buf, (int)(n * sizeof buf[0])) == 1) {
            char txt[64];
            const char *json = vosk_recognizer_result(rec);
            if (vc_json_text(json, txt, sizeof txt) != 0 || txt[0] == 0) continue;
            int cmd = vc_match(txt);
            printf("heard: \"%s\"%s\n", txt, cmd == VC_NONE ? "  (ignored)" : "");
            fflush(stdout);
            if (cmd == VC_NONE) continue;
            vc_target_t t = { atomic_load(&shared->speed), atomic_load(&shared->turn) };
            vc_apply(&t, cmd);
            atomic_store(&shared->speed, t.speed);
            atomic_store(&shared->turn, t.turn);
            atomic_store(&shared->last_cmd, cmd);
            atomic_fetch_add(&shared->seq, 1);
            say_back(cmd);
            printf("  command: %s -> speed %.0f, turn %+.2f\n", vc_name(cmd), t.speed, t.turn);
            fflush(stdout);
        }
    }
out:
    if (cap) snd_pcm_close(cap);
    if (rec) vosk_recognizer_free(rec);
    if (model) vosk_model_free(model);
    return NULL;
}

int voice_start(voice_shared_t *sh, const char *model_dir)
{
    shared = sh;
    atomic_store(&sh->last_cmd, VC_NONE);
    snprintf(model_path, sizeof model_path, "%s", model_dir);
    return pthread_create(&tid, NULL, run, NULL) == 0 ? 0 : -1;
}

void voice_stop(void)
{
    atomic_store(&shared->quit, 1);
    pthread_join(tid, NULL);
}
