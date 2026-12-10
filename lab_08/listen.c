/* 
* Bob Turney
* compile command
*          $ gcc listen.c -o listen -lvosk -lasound
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vosk_api.h>
#include <alsa/asoundlib.h>

#define SAMPLE_RATE 16000

int is_valid_word(const char *word)
{
    return strcmp(word, "cat") == 0 ||
           strcmp(word, "dog") == 0 ||
           strcmp(word, "student") == 0 ||
           strcmp(word, "teacher") == 0 ||
           strcmp(word, "help") == 0 ||
           strcmp(word, "exit") == 0;
}

int main(void)
{
    Model *model;
    VoskRecognizer *recognizer;

    snd_pcm_t *capture_handle;
    snd_pcm_hw_params_t *hw_params;

    short buffer[4096];

    printf("Loading speech model...\n");

    model = vosk_model_new("model");

    if (!model)
    {
        fprintf(stderr, "Failed to load model\n");
        return 1;
    }

    recognizer = vosk_recognizer_new(model, SAMPLE_RATE);

    if (snd_pcm_open(&capture_handle,
                     "default",
                     SND_PCM_STREAM_CAPTURE,
                     0) < 0)
    {
        fprintf(stderr, "Cannot open microphone\n");
        return 1;
    }

    snd_pcm_hw_params_malloc(&hw_params);
    snd_pcm_hw_params_any(capture_handle, hw_params);
    snd_pcm_hw_params_set_access(
        capture_handle,
        hw_params,
        SND_PCM_ACCESS_RW_INTERLEAVED);

    snd_pcm_hw_params_set_format(
        capture_handle,
        hw_params,
        SND_PCM_FORMAT_S16_LE);

    snd_pcm_hw_params_set_rate(
        capture_handle,
        hw_params,
        SAMPLE_RATE,
        0);

    snd_pcm_hw_params_set_channels(
        capture_handle,
        hw_params,
        1);

    snd_pcm_hw_params(capture_handle, hw_params);
    snd_pcm_hw_params_free(hw_params);

    snd_pcm_prepare(capture_handle);

    printf("\nSpeak one of:\n");
    printf("cat dog student teacher help exit\n\n");

    while (1)
    {
        int frames =
            snd_pcm_readi(capture_handle,
                          buffer,
                          2048);

        if (frames < 0)
        {
            snd_pcm_prepare(capture_handle);
            continue;
        }

        if (vosk_recognizer_accept_waveform(
                recognizer,
                (const char *)buffer,
                frames * sizeof(short)))
        {
            const char *result =
                vosk_recognizer_result(recognizer);

            if (strstr(result, "cat"))
            {
                printf("Recognized: cat\n");
            }
            else if (strstr(result, "dog"))
            {
                printf("Recognized: dog\n");
            }
            else if (strstr(result, "student"))
            {
                printf("Recognized: student\n");
            }
            else if (strstr(result, "teacher"))
            {
                printf("Recognized: teacher\n");
            }
            else if (strstr(result, "help"))
            {
                printf("Recognized: help\n");
            }
            else if (strstr(result, "exit"))
            {
                printf("Recognized: exit\n");
                break;
            }
        }
    }

    snd_pcm_close(capture_handle);
    vosk_recognizer_free(recognizer);
    vosk_model_free(model);

    return 0;
}