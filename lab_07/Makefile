# Lab 07 build. Shared modules live in ~/dev/cpe4700/modules/
MOD_DIR ?= ../modules

CC      = gcc
CFLAGS  = -Wall -Wextra -O2 -I$(MOD_DIR) -I.
LDLIBS  = -lgpiod -lpthread -lm

GTK4_CFLAGS = $(shell pkg-config --cflags gtk4)
GTK4_LIBS   = $(shell pkg-config --libs gtk4)

SRCS = main.c balance_ctrl.c fall_ctrl.c recover_ctrl.c reward.c tune_gui.c $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c \
       $(MOD_DIR)/bno055.c $(MOD_DIR)/gamepad.c

lab07: $(SRCS) balance_ctrl.h fall_ctrl.h recover_ctrl.h reward.h tune_shared.h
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
THR_SRCS = main_thr.c thr_core.c thr_ctrl.c balance_ctrl.c fall_ctrl.c recover_ctrl.c reward.c tune_gui.c $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c \
           $(MOD_DIR)/bno055.c $(MOD_DIR)/gamepad.c

lab07_thr: $(THR_SRCS) thr_shared.h thr_ctrl.h balance_ctrl.h tune_shared.h
	$(CC) $(CFLAGS) -pthread $(GTK4_CFLAGS) -o $@ $(THR_SRCS) $(LDLIBS) $(GTK4_LIBS)

# Off-robot check of the threaded build: the real thr_core.c with fake imu, pwm, encoder and gamepad (stubs/). No hardware.
# THR_TEST_DIR is where the window-mode check writes its CSV files (a scratch folder).
THR_TEST_DIR ?= /tmp
test_thr: test_thr.c thr_core.c thr_ctrl.c balance_ctrl.c stubs/stub_hw.c stubs/stub_hw.h thr_shared.h balance_ctrl.h
	$(CC) $(CFLAGS) -pthread -o $@ test_thr.c thr_core.c thr_ctrl.c balance_ctrl.c stubs/stub_hw.c -lm

test_thr_ctrl: test_thr_ctrl.c thr_ctrl.c thr_ctrl.h balance_ctrl.c balance_ctrl.h
	$(CC) $(CFLAGS) -o $@ test_thr_ctrl.c thr_ctrl.c balance_ctrl.c -lm

check_thr: test_thr test_thr_ctrl
	./test_thr_ctrl
	THR_TEST_DIR=$(THR_TEST_DIR) ./test_thr

# ---- Wedge pickup test (GTK window): bursts from the wheels to lift the robot off its wedge. See wedge_main.c ----
WEDGE_SRCS = wedge_main.c wedge_core.c wedge_gui.c balance_ctrl.c $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c \
             $(MOD_DIR)/bno055.c

wedge: $(WEDGE_SRCS) wedge_core.h wedge_shared.h balance_ctrl.h
	$(CC) $(CFLAGS) -pthread $(GTK4_CFLAGS) -o $@ $(WEDGE_SRCS) $(LDLIBS) $(GTK4_LIBS)

# Off-robot check of the wedge test sequence. No hardware, no motors.
test_wedge: test_wedge.c wedge_core.c wedge_core.h balance_ctrl.c balance_ctrl.h
	$(CC) $(CFLAGS) -o $@ test_wedge.c wedge_core.c balance_ctrl.c -lm

check_wedge: test_wedge
	./test_wedge

clean:
	rm -f lab07 lab07_thr wedge test_wedge fall_test test_fall test_recover test_ctrl test_cutoff joystick_test test_thr test_thr_ctrl
.PHONY: check check_thr check_wedge check_fall check_recover clean

# ---- Fall test, step 1: fall detection + braking, no gamepad. See fall_main.c ----
FALL_SRCS = fall_main.c fall_ctrl.c balance_ctrl.c $(MOD_DIR)/pwm.c $(MOD_DIR)/encoder.c $(MOD_DIR)/imu.c $(MOD_DIR)/bno055.c

fall_test: $(FALL_SRCS) fall_ctrl.h balance_ctrl.h
	$(CC) $(CFLAGS) -pthread -o $@ $(FALL_SRCS) $(LDLIBS)

# Off-robot check of the fall logic. No hardware, no motors.
test_fall: test_fall.c fall_ctrl.c fall_ctrl.h balance_ctrl.c balance_ctrl.h
	$(CC) $(CFLAGS) -o $@ test_fall.c fall_ctrl.c balance_ctrl.c -lm

check_fall: test_fall
	./test_fall

# ---- Step 2: wedge recovery (sit on a wedge, get up, drive away from it). Control logic only. ----
test_recover: test_recover.c recover_ctrl.c recover_ctrl.h reward.c reward.h fall_ctrl.c fall_ctrl.h balance_ctrl.c balance_ctrl.h
	$(CC) $(CFLAGS) -o $@ test_recover.c recover_ctrl.c reward.c fall_ctrl.c balance_ctrl.c -lm

check_recover: test_recover
	./test_recover

# ---- Drive calibrate reward and learner. Control logic only. ----
test_reward: test_reward.c reward.c reward.h
	$(CC) $(CFLAGS) -o $@ test_reward.c reward.c -lm

check_reward: test_reward
	./test_reward
