#include <alsa/asoundlib.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>

#include "vosk_api.h"

#define SAMPLE_RATE 16000
#define CHANNELS 1
#define FRAMES_PER_BUFFER 4096

static const char grammar[] =
    "[\"forward\", \"reverse\", \"left\", \"right\", "
    "\"fast\", \"slow\", \"stop\"]";

static volatile sig_atomic_t keep_running = 1;

static void handle_interrupt(int signal_number)
{
    (void)signal_number;
    keep_running = 0;
}

static int configure_capture(snd_pcm_t *capture)
{
    snd_pcm_hw_params_t *hardware_params = NULL;
    unsigned int sample_rate = SAMPLE_RATE;
    int status;

    status = snd_pcm_hw_params_malloc(&hardware_params);
    if (status < 0)
    {
        fprintf(stderr, "Unable to allocate ALSA hardware parameters: %s\n",
                snd_strerror(status));
        return -1;
    }

    status = snd_pcm_hw_params_any(capture, hardware_params);
    if (status < 0)
    {
        fprintf(stderr, "Unable to initialize ALSA hardware parameters: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params_set_access(
        capture, hardware_params, SND_PCM_ACCESS_RW_INTERLEAVED);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA access mode: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params_set_format(
        capture, hardware_params, SND_PCM_FORMAT_S16_LE);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA sample format: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params_set_rate_near(
        capture, hardware_params, &sample_rate, NULL);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA sample rate: %s\n",
                snd_strerror(status));
        goto fail;
    }
    if (sample_rate != SAMPLE_RATE)
    {
        fprintf(stderr, "Microphone does not support a 16 kHz sample rate\n");
        goto fail;
    }

    status = snd_pcm_hw_params_set_channels(
        capture, hardware_params, CHANNELS);
    if (status < 0)
    {
        fprintf(stderr, "Unable to set ALSA channel count: %s\n",
                snd_strerror(status));
        goto fail;
    }

    status = snd_pcm_hw_params(capture, hardware_params);
    if (status < 0)
    {
        fprintf(stderr, "Unable to apply ALSA hardware parameters: %s\n",
                snd_strerror(status));
        goto fail;
    }

    snd_pcm_hw_params_free(hardware_params);
    return 0;

fail:
    snd_pcm_hw_params_free(hardware_params);
    return -1;
}

int main(int argc, char **argv)
{
    snd_pcm_t *capture = NULL;
    VoskModel *model = NULL;
    VoskRecognizer *recognizer = NULL;
    short audio_data[FRAMES_PER_BUFFER];
    int exit_status = EXIT_FAILURE;
    int status;

    if (signal(SIGINT, handle_interrupt) == SIG_ERR)
    {
        fprintf(stderr, "Unable to install interrupt handler\n");
        return EXIT_FAILURE;
    }

    if (argc != 2)
    {
        fprintf(stderr, "Usage: %s <vosk-model-directory>\n", argv[0]);
        return EXIT_FAILURE;
    }

    model = vosk_model_new(argv[1]);
    if (model == NULL)
    {
        fprintf(stderr, "Unable to load Vosk model: %s\n", argv[1]);
        goto cleanup;
    }

    recognizer = vosk_recognizer_new_grm(
        model, (float)SAMPLE_RATE, grammar);
    if (recognizer == NULL)
    {
        fprintf(stderr, "Unable to create Vosk recognizer\n");
        goto cleanup;
    }

    status = snd_pcm_open(
        &capture, "default", SND_PCM_STREAM_CAPTURE, 0);
    if (status < 0)
    {
        fprintf(stderr, "Unable to open microphone: %s\n",
                snd_strerror(status));
        goto cleanup;
    }

    if (configure_capture(capture) != 0)
    {
        goto cleanup;
    }

    status = snd_pcm_prepare(capture);
    if (status < 0)
    {
        fprintf(stderr, "Unable to prepare microphone: %s\n",
                snd_strerror(status));
        goto cleanup;
    }

    printf("Listening for commands: forward, reverse, left, right, "
           "fast, slow, stop\n");
    printf("Press Ctrl+C to exit.\n");

    while (keep_running)
    {
        snd_pcm_sframes_t frames_read = snd_pcm_readi(
            capture, audio_data, FRAMES_PER_BUFFER);

        if (frames_read == -EINTR && !keep_running)
        {
            break;
        }

        if (frames_read == -EPIPE)
        {
            fprintf(stderr, "Microphone overrun; recovering\n");
            status = snd_pcm_prepare(capture);
            if (status < 0)
            {
                fprintf(stderr, "Unable to recover microphone: %s\n",
                        snd_strerror(status));
                goto cleanup;
            }
            continue;
        }

        if (frames_read < 0)
        {
            fprintf(stderr, "Unable to read microphone: %s\n",
                    snd_strerror((int)frames_read));
            goto cleanup;
        }

        if (frames_read == 0)
        {
            continue;
        }

        status = vosk_recognizer_accept_waveform(
            recognizer,
            (const char *)audio_data,
            (int)(frames_read * CHANNELS * sizeof(audio_data[0])));
        if (status < 0)
        {
            fprintf(stderr, "Speech recognition failed\n");
            goto cleanup;
        }
        if (status == 1)
        {
            printf("%s\n", vosk_recognizer_result(recognizer));
            fflush(stdout);
        }
    }

    printf("\nStopping speech recognition.\n");
    printf("%s\n", vosk_recognizer_final_result(recognizer));
    exit_status = EXIT_SUCCESS;

cleanup:
    if (capture != NULL)
    {
        snd_pcm_close(capture);
    }
    if (recognizer != NULL)
    {
        vosk_recognizer_free(recognizer);
    }
    if (model != NULL)
    {
        vosk_model_free(model);
    }

    return exit_status;
}
