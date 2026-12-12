# Lab 09: color cards. make test (fake data) | make camera_demo (camera + threshold log, no motors) | make wheel_demo (camera to wheels)
MOD_DIR = ../modules
GST     = $(shell pkg-config --cflags --libs gstreamer-1.0 gstreamer-app-1.0)
CFLAGS  = -Wall -Wextra -O2 -I$(MOD_DIR)
all: test_color camera_demo wheel_demo
test_color: test_color.c color_cmd.c color_cmd.h
	gcc $(CFLAGS) test_color.c color_cmd.c -o $@
camera_demo: camera_demo.c camera_thread.c camera_thread.h color_cmd.c color_cmd.h
	gcc $(CFLAGS) camera_demo.c camera_thread.c color_cmd.c -o $@ $(GST) -lpthread -lm
wheel_demo: wheel_demo.c camera_thread.c camera_thread.h color_cmd.c color_cmd.h
	gcc $(CFLAGS) wheel_demo.c camera_thread.c color_cmd.c $(MOD_DIR)/pwm.c -o $@ $(GST) -lgpiod -lpthread -lm
test: test_color
	./test_color
.PHONY: all test
