#define _POSIX_C_SOURCE 200809L
#include "voice_thread.h"
#include <alsa/asoundlib.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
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
    const char *dev = getenv("VOICE_DEVICE") ? getenv("VOICE_DEVICE") : "default";
    printf("voice: loading speech model (a few seconds)...\n"); fflush(stdout);
    VoskModel *model = vosk_model_new(model_path);
    VoskRecognizer *rec = model ? vosk_recognizer_new_grm(model, (float)RATE, grammar) : NULL;
    if (!rec) { fprintf(stderr, "voice: cannot load Vosk model %s\n", model_path); goto out; }
    int er = snd_pcm_open(&cap, dev, SND_PCM_STREAM_CAPTURE, 0);
    if (er >= 0) er = snd_pcm_set_params(cap, SND_PCM_FORMAT_S16_LE, SND_PCM_ACCESS_RW_INTERLEAVED, 1, RATE, 1, 200000);
    if (er < 0) {
        fprintf(stderr, "voice: CANNOT OPEN THE MICROPHONE \"%s\": %s\n"
                        "voice: if you ran with sudo, the user's audio is not visible to root. Try: sudo -E env PULSE_SERVER=unix:/run/user/%d/pulse/native ...\n",
                dev, snd_strerror(er), (int)getuid() ? (int)getuid() : 1000);
        goto out;
    }
    printf("voice: LISTENING on \"%s\". Say a word. (mic level bar shows below; no bar movement = no sound reaching the program)\n", dev); fflush(stdout);
    long blocks = 0; char lastp[64] = "";
    while (!atomic_load(&shared->quit)) {
        snd_pcm_sframes_t n = snd_pcm_readi(cap, buf, FRAMES);
        if (n < 0) { snd_pcm_recover(cap, (int)n, 1); continue; }
        if (n == 0) continue;
        if (++blocks % 8 == 0) {                         /* about once a second: mic level, so silence is visible */
            int pk = 0; for (int i = 0; i < n; i++) { int a = abs(buf[i]); if (a > pk) pk = a; }
            int bars = (int)(20.0 * log10(1.0 + pk) / log10(32768.0));
            printf("\rmic level [%-20.*s] peak %5d   ", bars, "####################", pk); fflush(stdout);
        }
        int acc = vosk_recognizer_accept_waveform(rec, (const char *)buf, (int)(n * sizeof buf[0]));
        if (acc == 0) {                                  /* live echo while you are still talking */
            char pt[64] = "";
            vc_json_field(vosk_recognizer_partial_result(rec), "partial", pt, sizeof pt);
            if (pt[0] && strcmp(pt, lastp)) { printf("\n  hearing: %s\n", pt); fflush(stdout); snprintf(lastp, sizeof lastp, "%s", pt); }
        }
        if (acc == 1) {
            lastp[0] = 0;
            char txt[64];
            const char *json = vosk_recognizer_result(rec);
            if (vc_json_text(json, txt, sizeof txt) != 0 || txt[0] == 0) continue;
            int cmd = vc_match(txt);
            printf("\nHEARD: \"%s\"%s\n", txt, cmd == VC_NONE ? "  (ignored)" : "");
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
