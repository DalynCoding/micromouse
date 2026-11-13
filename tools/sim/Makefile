# Host build of firmware/App/maze for the mms simulator.
#   make          build build/mms_mouse
#   make check    run it against mock_mms.py (no GUI needed)
#   make clean
CC      ?= gcc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -Wshadow
APP     := ../../firmware/App
BUILD   := build
BIN     := $(BUILD)/mms_mouse

# mms mazes can be up to 32 x 32 (half-size); classic mazes are 16 x 16.
DEFS    := -DMAZE_MAX_SIZE=32

SRCS := main.c mms_api.c $(APP)/maze/maze.c $(APP)/maze/floodfill.c $(APP)/maze/planner.c
HDRS := mms_api.h $(wildcard $(APP)/maze/*.h)

.PHONY: all check clean
all: $(BIN)

$(BIN): $(SRCS) $(HDRS)
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) $(DEFS) -I$(APP) $(SRCS) -o $@

check: $(BIN)
	python3 -I mock_mms.py --seeds 10 ./$(BIN)

clean:
	rm -rf $(BUILD)
