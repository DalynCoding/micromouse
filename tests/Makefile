# Host unit tests for the pure-C firmware modules (App/maze, App/control/pid+profile,
# App/config.h derived constants).
#   make        build and run all tests
#   make clean
CC      ?= gcc
CFLAGS  ?= -std=c11 -O1 -g -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion \
           -Wno-sign-conversion -Wdouble-promotion
SAN     := -fsanitize=address,undefined -fno-sanitize-recover=all
APP     := ../firmware/App
BUILD   := build

MAZE_SRCS    := $(APP)/maze/maze.c $(APP)/maze/floodfill.c $(APP)/maze/planner.c
CONTROL_SRCS := $(APP)/control/pid.c $(APP)/control/profile.c

TESTS := $(BUILD)/test_maze $(BUILD)/test_control $(BUILD)/test_config

.PHONY: all test clean
all: test

$(BUILD):
	mkdir -p $@

$(BUILD)/test_maze: test_maze.c $(MAZE_SRCS) $(wildcard $(APP)/maze/*.h) | $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -I$(APP) test_maze.c $(MAZE_SRCS) -o $@

$(BUILD)/test_control: test_control.c $(CONTROL_SRCS) $(APP)/control/pid.h $(APP)/control/profile.h | $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -I$(APP) test_control.c $(CONTROL_SRCS) -lm -o $@

$(BUILD)/test_config: test_config.c $(APP)/config.h | $(BUILD)
	$(CC) $(CFLAGS) $(SAN) -I$(APP) test_config.c -lm -o $@

test: $(TESTS)
	@for t in $(TESTS); do ./$$t || exit 1; done

clean:
	rm -rf $(BUILD)
