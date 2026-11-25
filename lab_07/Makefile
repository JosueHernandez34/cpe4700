# Lab 07 build. Shared modules live in ~/dev/cpe4700/modules/
MOD_DIR ?= ../modules

CC      = gcc
CFLAGS  = -Wall -Wextra -O2 -I$(MOD_DIR) -I.
LDLIBS  = -lgpiod -lpthread -lm

GTK4_CFLAGS = $(shell pkg-config --cflags gtk4)
GTK4_LIBS   = $(shell pkg-config --libs gtk4)

SRCS = main.c balance_ctrl.c tune_gui.c $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c \
       $(MOD_DIR)/bno055.c $(MOD_DIR)/gamepad.c

lab07: $(SRCS) balance_ctrl.h tune_shared.h
	$(CC) $(CFLAGS) $(GTK4_CFLAGS) -o $@ $(SRCS) $(LDLIBS) $(GTK4_LIBS)

# Gamepad mapping check. No motors, no IMU. Run: sudo ./joystick_test   (or: sudo ./joystick_test live)
joystick_test: joystick_test.c balance_ctrl.c balance_ctrl.h $(MOD_DIR)/gamepad.c
	$(CC) $(CFLAGS) -o $@ joystick_test.c balance_ctrl.c $(MOD_DIR)/gamepad.c -lpthread -lm

# Control-logic check with fake measurements. No hardware, no motors.

test_ctrl: test_ctrl.c balance_ctrl.c balance_ctrl.h
	$(CC) $(CFLAGS) -o $@ test_ctrl.c balance_ctrl.c -lm

# Cutoff rule with the real default stop angles.
test_cutoff: test_cutoff.c balance_ctrl.h
	$(CC) $(CFLAGS) -o $@ test_cutoff.c -lm

check: test_ctrl test_cutoff
	./test_ctrl
	./test_cutoff

# ---- Threaded build (runs beside lab07; see thr_shared.h). Built with -pthread. ----
THR_SRCS = main_thr.c thr_core.c balance_ctrl.c tune_gui.c $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c \
           $(MOD_DIR)/bno055.c $(MOD_DIR)/gamepad.c

lab07_thr: $(THR_SRCS) thr_shared.h balance_ctrl.h tune_shared.h
	$(CC) $(CFLAGS) -pthread $(GTK4_CFLAGS) -o $@ $(THR_SRCS) $(LDLIBS) $(GTK4_LIBS)

# Off-robot check of the threaded build: the real thr_core.c with fake imu, pwm, encoder and gamepad (stubs/). No hardware.
# THR_TEST_DIR is where the window-mode check writes its CSV files (a scratch folder).
THR_TEST_DIR ?= /tmp
test_thr: test_thr.c thr_core.c balance_ctrl.c stubs/stub_hw.c stubs/stub_hw.h thr_shared.h balance_ctrl.h
	$(CC) $(CFLAGS) -pthread -o $@ test_thr.c thr_core.c balance_ctrl.c stubs/stub_hw.c -lm

check_thr: test_thr
	THR_TEST_DIR=$(THR_TEST_DIR) ./test_thr

clean:
	rm -f lab07 lab07_thr test_ctrl test_cutoff joystick_test test_thr
.PHONY: check check_thr clean
