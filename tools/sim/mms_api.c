/*
 * mms_api.c - see mms_api.h.
 */
#include "mms_api.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void send_line(const char *line)
{
    fputs(line, stdout);
    fputc('\n', stdout);
    fflush(stdout);
}

static void read_line(char *buf, size_t n)
{
    if (fgets(buf, (int)n, stdin) == NULL) {
        exit(0); /* mms closed the pipe (stop button) */
    }
    buf[strcspn(buf, "\r\n")] = '\0';
}

static int get_int(const char *cmd)
{
    char buf[32];
    send_line(cmd);
    read_line(buf, sizeof buf);
    return atoi(buf);
}

static bool get_bool(const char *cmd)
{
    char buf[32];
    send_line(cmd);
    read_line(buf, sizeof buf);
    return strcmp(buf, "true") == 0;
}

static bool get_ack(const char *cmd)
{
    char buf[32];
    send_line(cmd);
    read_line(buf, sizeof buf);
    return strcmp(buf, "ack") == 0;
}

int mms_maze_width(void)  { return get_int("mazeWidth"); }
int mms_maze_height(void) { return get_int("mazeHeight"); }

bool mms_wall_front(void) { return get_bool("wallFront"); }
bool mms_wall_right(void) { return get_bool("wallRight"); }
bool mms_wall_left(void)  { return get_bool("wallLeft"); }

bool mms_move_forward(int cells)
{
    /* One cell per command: works with every mms version (multi-cell
     * "moveForward N" only exists in newer ones). */
    for (int i = 0; i < cells; i++) {
        if (!get_ack("moveForward")) {
            return false;
        }
    }
    return true;
}

void mms_turn_right(void) { get_ack("turnRight"); }
void mms_turn_left(void)  { get_ack("turnLeft"); }

void mms_set_wall(int x, int y, char direction)
{
    printf("setWall %d %d %c\n", x, y, direction);
    fflush(stdout);
}

void mms_set_color(int x, int y, char color)
{
    printf("setColor %d %d %c\n", x, y, color);
    fflush(stdout);
}

void mms_clear_all_color(void) { send_line("clearAllColor"); }

void mms_set_text(int x, int y, const char *text)
{
    printf("setText %d %d %s\n", x, y, text);
    fflush(stdout);
}

void mms_clear_all_text(void) { send_line("clearAllText"); }

bool mms_was_reset(void) { return get_bool("wasReset"); }
void mms_ack_reset(void) { get_ack("ackReset"); }
