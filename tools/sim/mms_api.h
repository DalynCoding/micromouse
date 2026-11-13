/*
 * mms_api.h - client side of the mms simulator protocol (github.com/mackorone/mms).
 *
 * mms starts the mouse program and talks to it over stdin/stdout: the program writes
 * a command line to stdout and, for queries, reads the answer line from stdin.
 * Anything written to stderr shows up in the mms log window.
 */
#ifndef MMS_API_H
#define MMS_API_H

#include <stdbool.h>

int mms_maze_width(void);
int mms_maze_height(void);

bool mms_wall_front(void);
bool mms_wall_right(void);
bool mms_wall_left(void);

/* Returns false if the mouse crashed into a wall. */
bool mms_move_forward(int cells);
void mms_turn_right(void);
void mms_turn_left(void);

/* direction: 'n', 'e', 's', 'w'. color: mms colour letter, e.g. 'G' green, 'B' blue,
 * 'Y' yellow, 'R' red, 'c' cyan, 'o' orange. */
void mms_set_wall(int x, int y, char direction);
void mms_set_color(int x, int y, char color);
void mms_clear_all_color(void);
void mms_set_text(int x, int y, const char *text);
void mms_clear_all_text(void);

bool mms_was_reset(void);
void mms_ack_reset(void);

#endif /* MMS_API_H */
