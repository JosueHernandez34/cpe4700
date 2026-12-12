VOSK = /home/user-4700/vosk-linux-aarch64-0.3.45
CFLAGS = -Wall -Wextra -O2 -I$(VOSK)
all: test_voice voice_demo
test_voice: test_voice.c voice_cmd.c voice_cmd.h
	gcc $(CFLAGS) test_voice.c voice_cmd.c -o $@
voice_demo: voice_demo.c voice_thread.c voice_cmd.c voice_thread.h voice_cmd.h
	gcc $(CFLAGS) voice_demo.c voice_thread.c voice_cmd.c -o $@ -L$(VOSK) -lvosk -lasound -lpthread -lm -Wl,-rpath,$(VOSK)
test: test_voice
	./test_voice
.PHONY: all test

wheel_demo: wheel_demo.c voice_thread.c voice_cmd.c voice_thread.h voice_cmd.h
	gcc $(CFLAGS) -I../modules wheel_demo.c voice_thread.c voice_cmd.c ../modules/pwm.c ../modules/encoder.c -o $@ -L$(VOSK) -lvosk -lasound -lgpiod -lpthread -lm -Wl,-rpath,$(VOSK)
