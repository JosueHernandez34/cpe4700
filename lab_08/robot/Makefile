# Lab 08: lab07_thr (threaded build) with the voice target. Run: make && sudo ./lab08_voice --drive --voice --kp ... (same gains as lab_07)
MOD_DIR = ../../modules
VOSK    = /home/user-4700/vosk-linux-aarch64-0.3.45
CC      = gcc
CFLAGS  = -Wall -Wextra -O2 -I$(MOD_DIR) -I. -I$(VOSK)
LDLIBS  = -lgpiod -lpthread -lm -L$(VOSK) -lvosk -lasound -Wl,-rpath,$(VOSK)
GTK4_CFLAGS = $(shell pkg-config --cflags gtk4)
GTK4_LIBS   = $(shell pkg-config --libs gtk4)
SRCS = main_thr.c thr_core.c thr_ctrl.c balance_ctrl.c fall_ctrl.c recover_ctrl.c reward.c tune_gui.c voice_cmd.c voice_thread.c \
       $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c $(MOD_DIR)/bno055.c $(MOD_DIR)/gamepad.c
lab08_voice: $(SRCS) thr_shared.h thr_ctrl.h balance_ctrl.h tune_shared.h voice_thread.h voice_cmd.h
	$(CC) $(CFLAGS) -pthread $(GTK4_CFLAGS) -o $@ $(SRCS) $(LDLIBS) $(GTK4_LIBS)
