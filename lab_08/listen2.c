/* 
* Bob Turney
* compile command
*          $ gcc listen.c -o listen -lvosk -lasound
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BUFFER_SIZE 1024

int main(void)
{
    FILE *fp;
    char line[BUFFER_SIZE];

    printf("=================================\n");
    printf(" Voice Command Recognition\n");
    printf("=================================\n");
    printf("Speak one of:\n");
    printf("cat, dog, student, teacher, help, exit\n\n");

    while (1)
    {
        printf("Speak now...\n");

        /*
         * Record 3 seconds of audio from the default microphone.
         */
        system("arecord -q -D default -f S16_LE -r 16000 -c 1 -d 3 speech.wav");

        /*
         * Run PocketSphinx and capture its output.
         */
        fp = popen(
            "pocketsphinx_continuous "
            "-infile speech.wav 2>/dev/null",
            "r");

        if (fp == NULL)
        {
            perror("popen");
            return 1;
        }

        while (fgets(line, sizeof(line), fp) != NULL)
        {
            if (strstr(line, "cat"))
            {
                printf("Recognized: cat\n");
                break;
            }
            else if (strstr(line, "dog"))
            {
                printf("Recognized: dog\n");
                break;
            }
            else if (strstr(line, "student"))
            {
                printf("Recognized: student\n");
                break;
            }
            else if (strstr(line, "teacher"))
            {
                printf("Recognized: teacher\n");
                break;
            }
            else if (strstr(line, "help"))
            {
                printf("Recognized: help\n");
                break;
            }
            else if (strstr(line, "exit"))
            {
                printf("Recognized: exit\n");

                pclose(fp);

                remove("speech.wav");

                printf("Program terminated.\n");
                return 0;
            }
        }

        pclose(fp);
    }

    return 0;
}