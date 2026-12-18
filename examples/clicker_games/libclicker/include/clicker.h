#pragma once

// Shared layer of the slide clicker games: the screen (through u8g2), the
// buttons, the focus manager, and the screens the games have in common (title,
// exit confirmation, game over).
//
// The games run at a fixed frame rate: a frame starts with `clicker_now()`
// and ends with `clicker_pace()`. While the game is not focused, i.e., not
// shown on the screen, `clicker_pace()` waits for the focus to return.

#include <stdbool.h>
#include <stdint.h>

#include <u8g2.h>

#ifdef __cplusplus
extern "C" {
#endif

// Buttons, as numbered by the kernel.
enum {
  BTN_LEFT,
  BTN_UP,
  BTN_DOWN,
  BTN_RIGHT,
  BTN_SIDE,
  BTN_COUNT,
};

// Button masks, for `clicker_presses()` and `clicker_title()`.
#define KEY(button) (1u << (button))
// The right and side buttons both fire, or start.
#define KEYS_FIRE (KEY(BTN_RIGHT) | KEY(BTN_SIDE))

#define SCREEN_W 128
#define SCREEN_H 64

// Fonts: text is drawn with its top at the given y.
#define FONT_TEXT  u8g2_font_6x10_tr
#define FONT_TITLE u8g2_font_helvB12_tr
// Height of a line of FONT_TEXT.
#define TEXT_H 9

// Sets up the screen, the buttons and the focus manager. Returns the u8g2
// object to draw with, or NULL if the board has no screen.
u8g2_t* clicker_init(void);

// Buttons.
bool clicker_held(int button);
bool clicker_fire_held(void);
bool clicker_any_held(void);
// Buttons pressed since the last call, as a mask of KEY(button).
uint32_t clicker_presses(void);
void clicker_wait_release(void);

// Time: the start of a frame, in alarm ticks.
uint32_t clicker_now(void);
uint32_t clicker_ms_since(uint32_t start);
void clicker_delay_ms(uint32_t ms);
// Ends a frame that started at `start`, `frame_ms` after it. If the game lost
// the focus, waits until it gets it back and returns true: the game was
// paused.
bool clicker_pace(uint32_t start, uint32_t frame_ms);
// After a pause, shows "PAUSED" over the last frame until FIRE is pressed.
void clicker_resume(void);
// Gives the screen back to the menu, and waits until the game gets it again.
void clicker_to_menu(void);

// Random integer in [lo, hi].
int clicker_random(int lo, int hi);

// Text with its top at y, horizontally centered.
void clicker_text_c(const char* s, int y);

// Asks whether to exit to the menu. If the user confirms, gives the screen
// back to the menu and returns true once the game gets it again.
bool clicker_confirm_exit(void);

// Title screen loop. `draw(frame)` paints the art, the hints cycle along the
// bottom line. Returns the first button in `keys` that is pressed. The left
// button asks whether to exit to the menu. After a minute without input, the
// animation stops until a button is pressed.
int clicker_title(void (*draw)(int frame), const char* const* hints, int hint_count, uint32_t keys);

// Inverts the screen a few times.
void clicker_flash(void);

// Flashes and shows the score; returns on FIRE (still held: play again), or
// after 20 s.
void clicker_game_over(int score, int best);

// title -> play -> game over -> (FIRE: play again | title), until the title
// returns a key other than FIRE. `play` returns the score, or a negative
// value if the player exited the game. `best` keeps the best score (in RAM
// only).
void clicker_play_loop(int (*play)(void), int (*title_screen)(int best), int* best);

#ifdef __cplusplus
}
#endif
