#include <stdio.h>
#include <stdlib.h>

#include <u8g2-tock.h>
#include <u8g2.h>

#include <libtock-sync/peripherals/rng.h>
#include <libtock-sync/services/alarm.h>
#include <libtock/interface/button.h>
#include <libtock/peripherals/syscalls/alarm_syscalls.h>
#include <libtock/services/alarm.h>
#include <libtock/tock.h>

#include "clicker.h"

// The kernel's focus manager control driver: its upcall reports whether this
// process gained or lost the focus, i.e., the screen and the buttons.
#define FOCUS_CONTROL_DRIVER_NUM 0xC0001
#define FOCUS_CONTROL_UNFOCUS    7
#define FOCUS_EVENT_FOCUSED      1

#define TITLE_FRAME_MS 33
// Title and game over screens stop after this long without input.
#define IDLE_MS 60000

static u8g2_t u8g2;

// Whether this process is shown on the screen. Without a focus manager, it
// always is.
static bool focused = true;
// Buttons pressed since the last `clicker_presses()`.
static uint32_t pressed;

static void focus_event(int                          event,
                        __attribute__ ((unused)) int unused1,
                        __attribute__ ((unused)) int unused2,
                        __attribute__ ((unused)) void* opaque) {
  focused = event == FOCUS_EVENT_FOCUSED;
}

static void button_callback(returncode_t ret, int button, bool is_pressed) {
  if (ret != RETURNCODE_SUCCESS || !is_pressed) return;
  pressed |= KEY(button);
  // Buttons are only delivered to the focused process. This also catches a
  // focus event that came before the process subscribed to it.
  focused = true;
}

u8g2_t* clicker_init(void) {
  if (u8g2_tock_init(&u8g2) != 0) return NULL;
  u8g2_SetFont(&u8g2, FONT_TEXT);
  u8g2_SetFontPosTop(&u8g2);
  u8g2_SetBitmapMode(&u8g2, 1);

  if (driver_exists(FOCUS_CONTROL_DRIVER_NUM)) {
    // The menu is focused when the board starts; it focuses this process
    // later.
    subscribe_return_t sret = subscribe(FOCUS_CONTROL_DRIVER_NUM, 0, focus_event, NULL);
    focused = !sret.success;
  }
  if (libtock_button_exists()) {
    for (int i = 0; i < BTN_COUNT; i++) {
      libtock_button_notify_on_press(i, button_callback);
    }
  }

  uint32_t seed = 0;
  int received  = 0;
  if (!libtocksync_rng_exists() ||
      libtocksync_rng_get_random_bytes((uint8_t*) &seed, sizeof(seed), sizeof(seed), &received) != RETURNCODE_SUCCESS) {
    libtock_alarm_command_read(&seed);
  }
  srand(seed);

  return &u8g2;
}

// --- Buttons ---

bool clicker_held(int button) {
  int value = 0;
  return libtock_button_read(button, &value) == RETURNCODE_SUCCESS && value;
}

bool clicker_fire_held(void) {
  return clicker_held(BTN_RIGHT) || clicker_held(BTN_SIDE);
}

bool clicker_any_held(void) {
  for (int i = 0; i < BTN_COUNT; i++) {
    if (clicker_held(i)) return true;
  }
  return false;
}

uint32_t clicker_presses(void) {
  uint32_t p = pressed;
  pressed = 0;
  return p;
}

void clicker_wait_release(void) {
  while (clicker_any_held()) {
    libtocksync_alarm_delay_ms(10);
  }
}

// --- Time and focus ---

uint32_t clicker_now(void) {
  uint32_t now = 0;
  libtock_alarm_command_read(&now);
  return now;
}

uint32_t clicker_ms_since(uint32_t start) {
  return libtock_alarm_ticks_to_ms(clicker_now() - start);
}

void clicker_delay_ms(uint32_t ms) {
  libtocksync_alarm_delay_ms(ms);
}

// Waits while the process is not focused; returns whether it had to.
static bool wait_for_focus(void) {
  if (focused) return false;
  while (!focused) {
    yield();
  }
  clicker_presses();
  return true;
}

bool clicker_pace(uint32_t start, uint32_t frame_ms) {
  uint32_t elapsed = clicker_ms_since(start);
  if (elapsed < frame_ms) libtocksync_alarm_delay_ms(frame_ms - elapsed);
  return wait_for_focus();
}

void clicker_resume(void) {
  // u8g2 draws on a copy of the last frame.
  int w = u8g2_GetDisplayWidth(&u8g2);
  int h = u8g2_GetDisplayHeight(&u8g2);
  u8g2_SetFont(&u8g2, FONT_TEXT);
  u8g2_SetDrawColor(&u8g2, 0);
  u8g2_DrawBox(&u8g2, 0, h / 2 - 12, w, 24);
  u8g2_SetDrawColor(&u8g2, 1);
  u8g2_DrawFrame(&u8g2, 0, h / 2 - 12, w, 24);
  clicker_text_c("PAUSED", h / 2 - 10);
  if (w >= SCREEN_W) {
    clicker_text_c("RIGHT/SIDE: go on", h / 2 + 1);
  } else {
    // Portrait: right may not point right.
    u8g2_SetFont(&u8g2, u8g2_font_5x7_tr);
    clicker_text_c("SIDE: go on", h / 2 + 2);
    u8g2_SetFont(&u8g2, FONT_TEXT);
  }
  u8g2_SendBuffer(&u8g2);

  clicker_wait_release();
  clicker_presses();
  while (!(clicker_presses() & KEYS_FIRE)) {
    yield();
    wait_for_focus();
  }
  clicker_wait_release();
}

void clicker_to_menu(void) {
  if (!driver_exists(FOCUS_CONTROL_DRIVER_NUM)) return;
  clicker_wait_release();
  if (command(FOCUS_CONTROL_DRIVER_NUM, FOCUS_CONTROL_UNFOCUS, 0, 0).type == TOCK_SYSCALL_SUCCESS) {
    focused = false;
  }
  wait_for_focus();
}

int clicker_random(int lo, int hi) {
  return lo + rand() % (hi - lo + 1);
}

void clicker_text_c(const char* s, int y) {
  int x = (u8g2_GetDisplayWidth(&u8g2) - u8g2_GetStrWidth(&u8g2, s)) / 2;
  u8g2_DrawStr(&u8g2, x, y, s);
}

// --- Common screens ---

bool clicker_confirm_exit(void) {
  clicker_wait_release();
  u8g2_ClearBuffer(&u8g2);
  u8g2_SetFont(&u8g2, FONT_TITLE);
  clicker_text_c("Exit?", 4);
  u8g2_SetFont(&u8g2, FONT_TEXT);
  clicker_text_c("Back to the menu", 26);
  clicker_text_c("RIGHT/SIDE: exit", 42);
  clicker_text_c("other: stay", 52);
  u8g2_SendBuffer(&u8g2);

  clicker_presses();
  uint32_t p;
  while (!(p = clicker_presses())) {
    yield();
    wait_for_focus();
  }
  clicker_wait_release();
  if (!(p & KEYS_FIRE)) return false;
  clicker_to_menu();
  return true;
}

// Stops until a button is pressed (the press is swallowed).
static void idle_until_press(void) {
  clicker_presses();
  while (!clicker_presses()) {
    yield();
  }
  clicker_wait_release();
}

int clicker_title(void (*draw)(int frame), const char* const* hints, int hint_count, uint32_t keys) {
  uint32_t idle_since = clicker_now();
  int frame           = 0;
  clicker_presses();
  while (1) {
    uint32_t t0 = clicker_now();
    uint32_t p  = clicker_presses();
    for (int k = 0; k < BTN_COUNT; k++) {
      if (p & keys & KEY(k)) return k;
    }
    if (p & KEY(BTN_LEFT)) {
      clicker_confirm_exit();
      idle_since = clicker_now();
      continue;
    }
    if (p) idle_since = t0;
    if (clicker_ms_since(idle_since) > IDLE_MS) {
      idle_until_press();
      idle_since = clicker_now();
    }
    frame++;
    u8g2_ClearBuffer(&u8g2);
    u8g2_SetFont(&u8g2, FONT_TEXT);
    draw(frame);
    u8g2_SetFont(&u8g2, FONT_TEXT);
    clicker_text_c(hints[frame / 45 % hint_count], 54);
    u8g2_SendBuffer(&u8g2);
    if (clicker_pace(t0, TITLE_FRAME_MS)) idle_since = clicker_now();
  }
}

void clicker_flash(void) {
  for (int i = 0; i < 6; i++) {
    // XOR inverts the whole screen.
    u8g2_SetDrawColor(&u8g2, 2);
    u8g2_DrawBox(&u8g2, 0, 0, u8g2_GetDisplayWidth(&u8g2), u8g2_GetDisplayHeight(&u8g2));
    u8g2_SetDrawColor(&u8g2, 1);
    u8g2_SendBuffer(&u8g2);
    libtocksync_alarm_delay_ms(80);
  }
}

void clicker_game_over(int score, int best) {
  char line[24];
  clicker_flash();
  u8g2_ClearBuffer(&u8g2);
  u8g2_SetFont(&u8g2, FONT_TITLE);
  clicker_text_c("GAME OVER", 2);
  u8g2_SetFont(&u8g2, FONT_TEXT);
  snprintf(line, sizeof(line), "score %d", score);
  clicker_text_c(line, 24);
  if (score > best) {
    clicker_text_c("NEW BEST!", 36);
  } else {
    snprintf(line, sizeof(line), "best %d", best);
    clicker_text_c(line, 36);
  }
  clicker_text_c("RIGHT/SIDE: again", 52);
  u8g2_SendBuffer(&u8g2);

  libtocksync_alarm_delay_ms(1000);
  clicker_wait_release();
  uint32_t start = clicker_now();
  while (clicker_ms_since(start) < 20000) {
    if (clicker_fire_held()) return;
    libtocksync_alarm_delay_ms(20);
    if (wait_for_focus()) start = clicker_now();
  }
}

void clicker_play_loop(int (*play)(void), int (*title_screen)(int best), int* best) {
  while (1) {
    int k = title_screen(*best);
    if (!(KEY(k) & KEYS_FIRE)) return;
    clicker_wait_release();
    while (1) {
      int score = play();
      if (score < 0) break;
      clicker_game_over(score, *best);
      if (score > *best) *best = score;
      if (!clicker_fire_held()) break;
      clicker_wait_release();
    }
  }
}
