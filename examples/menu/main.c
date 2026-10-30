#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <u8g2-tock.h>
#include <u8g2.h>

#include <libtock/interface/button.h>
#include <libtock/kernel/process_info.h>
#include <libtock/services/alarm.h>
#include <libtock/tock.h>

// The kernel's focus manager control driver.
#define FOCUS_CONTROL_DRIVER_NUM 0xC0001
#define FOCUS_CONTROL_FOCUS_PROCESS  1
#define FOCUS_CONTROL_FOCUS_MENU     2
#define FOCUS_CONTROL_SET_POWER      4
#define FOCUS_CONTROL_SET_BRIGHTNESS 5
// Focus event: the menu gained the focus, e.g., as the focused process
// returned it.
#define FOCUS_EVENT_FOCUSED 1

// The kernel's MAX17043 fuel gauge driver.
#define MAX17043_DRIVER_NUM   0xC0000
#define MAX17043_CMD_READ_SOC 2

// Process states reported by the process info driver.
#define PROCESS_STATE_STOPPED    3
#define PROCESS_STATE_FAULTED    4
#define PROCESS_STATE_TERMINATED 5
#define PROCESS_STATE_UNKNOWN    0xFF

#define MENU_NAME "menu"

enum {
  BUTTON_LEFT,
  BUTTON_UP,
  BUTTON_DOWN,
  BUTTON_RIGHT,
  BUTTON_SIDE,
  BUTTON_COUNT,
};

// Rows of the status bar, which is shown over the focused process if it asks
// for it.
#define BAR_ROWS 8
// Rows of the menu's list entries.
#define ROW_HEIGHT 11
#define VISIBLE_ROWS 5

// Holding down and side for this many 100 ms polls returns to the menu.
#define RECLAIM_POLLS 20

#define MAX_PROCESSES 8
#define NAME_LEN      16

static const uint32_t blank_timeouts_s[] = {0, 10, 30, 60, 300};
#define BLANK_TIMEOUT_COUNT (sizeof(blank_timeouts_s) / sizeof(blank_timeouts_s[0]))
#define BRIGHTNESS_LEVELS 8

static u8g2_t u8g2;

// The other processes.
static uint32_t process_ids[MAX_PROCESSES];
static char process_names[MAX_PROCESSES][NAME_LEN];
static int process_count;

// UI state.
enum page { PAGE_MAIN, PAGE_SETTINGS };
static enum page page = PAGE_MAIN;
static int selected;
static bool menu_focused = true;
static uint32_t focused_process;
static char focused_name[NAME_LEN];

// Settings.
static int brightness_level = 2;
static size_t blank_timeout = 2;

// Screen blanking.
static uint32_t idle_seconds;
static bool blanked;

// Battery state of charge in percent, or -1 if unknown.
static int battery_percent = -1;

// Work for the main loop.
static bool redraw         = true;
static bool battery_due    = true;
static bool check_focused  = false;

static libtock_alarm_t second_alarm;
static libtock_alarm_t reclaim_alarm;
static bool reclaim_polling;
static int reclaim_polls;

static returncode_t focus_control(uint32_t cmd, uint32_t arg) {
  return tock_command_return_novalue_to_returncode(command(FOCUS_CONTROL_DRIVER_NUM, cmd, arg, 0));
}

static void set_brightness(void) {
  uint32_t contrast = (brightness_level * 256 / BRIGHTNESS_LEVELS) - 1;
  focus_control(FOCUS_CONTROL_SET_BRIGHTNESS, contrast << 8);
}

static int process_state(uint32_t process_id) {
  uint32_t stats[4] = {0, 0, 0, PROCESS_STATE_UNKNOWN};
  if (libtock_process_info_get_process_stats(process_id, (uint8_t*) stats, sizeof(stats)) != RETURNCODE_SUCCESS) {
    return PROCESS_STATE_UNKNOWN;
  }
  return stats[3];
}

// Refresh the list of the other processes.
static void refresh_processes(void) {
  uint32_t ids[MAX_PROCESSES];
  uint32_t count = 0;
  process_count = 0;
  if (libtock_process_info_get_process_ids((uint8_t*) ids, sizeof(ids), &count) != RETURNCODE_SUCCESS) {
    return;
  }
  if (count > MAX_PROCESSES) count = MAX_PROCESSES;

  for (uint32_t i = 0; i < count; i++) {
    char name[NAME_LEN] = {0};
    libtock_process_info_get_process_name(ids[i], (uint8_t*) name, sizeof(name));
    name[NAME_LEN - 1] = '\0';
    if (strcmp(name, MENU_NAME) == 0) continue;

    process_ids[process_count] = ids[i];
    memcpy(process_names[process_count], name, NAME_LEN);
    process_count++;
  }
}

static void focus_process(int index) {
  uint32_t process_id = process_ids[index];
  if (process_state(process_id) == PROCESS_STATE_STOPPED) {
    // Start the process.
    libtock_process_info_set_process_state(process_id, 1);
  }

  if (focus_control(FOCUS_CONTROL_FOCUS_PROCESS, process_id) == RETURNCODE_SUCCESS) {
    menu_focused    = false;
    focused_process = process_id;
    memcpy(focused_name, process_names[index], NAME_LEN);
    redraw = true;
  }
}

static void focus_menu(void) {
  if (focus_control(FOCUS_CONTROL_FOCUS_MENU, 0) == RETURNCODE_SUCCESS) {
    menu_focused = true;
    page         = PAGE_MAIN;
    selected     = 0;
    redraw       = true;
  }
}

static void focus_event(int                          event,
                        __attribute__ ((unused)) int unused1,
                        __attribute__ ((unused)) int unused2,
                        __attribute__ ((unused)) void* opaque) {
  if (event == FOCUS_EVENT_FOCUSED && !menu_focused) {
    menu_focused = true;
    page         = PAGE_MAIN;
    selected     = 0;
    redraw       = true;
  }
}

// Navigation on the main page: the processes, then "Settings".
static void main_page_button(int button) {
  int entries = process_count + 1;
  switch (button) {
    case BUTTON_UP:
      selected = (selected + entries - 1) % entries;
      break;
    case BUTTON_DOWN:
      selected = (selected + 1) % entries;
      break;
    case BUTTON_RIGHT:
    case BUTTON_SIDE:
      if (selected < process_count) {
        focus_process(selected);
      } else {
        page     = PAGE_SETTINGS;
        selected = 0;
      }
      break;
  }
}

// Settings page entries.
enum { SETTING_BRIGHTNESS, SETTING_BLANK, SETTING_BACK, SETTING_COUNT };

static void settings_page_button(int button) {
  int delta = 0;
  switch (button) {
    case BUTTON_UP:
      selected = (selected + SETTING_COUNT - 1) % SETTING_COUNT;
      return;
    case BUTTON_DOWN:
      selected = (selected + 1) % SETTING_COUNT;
      return;
    case BUTTON_LEFT:
      if (selected == SETTING_BACK) {
        page     = PAGE_MAIN;
        selected = 0;
        return;
      }
      delta = -1;
      break;
    case BUTTON_RIGHT:
    case BUTTON_SIDE:
      if (selected == SETTING_BACK) {
        page     = PAGE_MAIN;
        selected = 0;
        return;
      }
      delta = 1;
      break;
  }

  switch (selected) {
    case SETTING_BRIGHTNESS:
      brightness_level += delta;
      if (brightness_level < 1) brightness_level = 1;
      if (brightness_level > BRIGHTNESS_LEVELS) brightness_level = BRIGHTNESS_LEVELS;
      set_brightness();
      break;
    case SETTING_BLANK:
      blank_timeout = (blank_timeout + BLANK_TIMEOUT_COUNT + delta) % BLANK_TIMEOUT_COUNT;
      break;
  }
}

// Poll the down and side buttons while either is held.
static void reclaim_poll(__attribute__ ((unused)) uint32_t now,
                         __attribute__ ((unused)) uint32_t scheduled,
                         __attribute__ ((unused)) void*    opaque) {
  int down = 0, side = 0;
  libtock_button_read(BUTTON_DOWN, &down);
  libtock_button_read(BUTTON_SIDE, &side);

  if (down && side) {
    if (++reclaim_polls >= RECLAIM_POLLS) {
      reclaim_polls = 0;
      if (!menu_focused) focus_menu();
    }
    return;
  }

  reclaim_polls = 0;
  if (!down && !side) {
    libtock_alarm_ms_cancel(&reclaim_alarm);
    reclaim_polling = false;
  }
}

static void button_callback(returncode_t ret, int button, bool pressed) {
  if (ret != RETURNCODE_SUCCESS) return;
  idle_seconds = 0;

  if (pressed && (button == BUTTON_DOWN || button == BUTTON_SIDE) && !reclaim_polling) {
    reclaim_polling = true;
    reclaim_polls   = 0;
    libtock_alarm_repeating_every_ms(100, reclaim_poll, NULL, &reclaim_alarm);
  }

  if (!pressed) return;

  // The first press only wakes up the screen.
  if (blanked) {
    blanked = false;
    focus_control(FOCUS_CONTROL_SET_POWER, 1);
    redraw = true;
    return;
  }

  // Buttons belong to the focused process.
  if (!menu_focused) return;

  if (page == PAGE_MAIN) {
    main_page_button(button);
  } else {
    settings_page_button(button);
  }
  redraw = true;
}

static void second_tick(__attribute__ ((unused)) uint32_t now,
                        __attribute__ ((unused)) uint32_t scheduled,
                        __attribute__ ((unused)) void*    opaque) {
  idle_seconds++;
  uint32_t timeout = blank_timeouts_s[blank_timeout];
  if (timeout != 0 && idle_seconds >= timeout && !blanked) {
    blanked = true;
    focus_control(FOCUS_CONTROL_SET_POWER, 0);
  }

  if (idle_seconds % 5 == 0) battery_due = true;
  check_focused = true;
}

static void read_battery(void) {
  if (!driver_exists(MAX17043_DRIVER_NUM)) return;

  syscall_return_t cret = command(MAX17043_DRIVER_NUM, MAX17043_CMD_READ_SOC, 0, 0);
  if (tock_command_return_novalue_to_returncode(cret) != RETURNCODE_SUCCESS) return;

  yield_waitfor_return_t yret = yield_wait_for(MAX17043_DRIVER_NUM, 0);
  if (tock_status_to_returncode((statuscode_t) yret.data0) == RETURNCODE_SUCCESS) {
    // The state of charge is in 1/256 %.
    battery_percent = yret.data1 / 256;
    if (battery_percent > 100) battery_percent = 100;
  }
}

// Draw the status bar: `title` on the left, the battery level on the right.
static void draw_bar(const char* title) {
  char battery[8] = "";
  if (battery_percent >= 0) {
    snprintf(battery, sizeof(battery), "%d%%", battery_percent);
  }

  int width = u8g2_GetDisplayWidth(&u8g2);
  u8g2_SetDrawColor(&u8g2, 1);
  u8g2_DrawBox(&u8g2, 0, 0, width, BAR_ROWS);
  u8g2_SetDrawColor(&u8g2, 0);
  u8g2_SetFont(&u8g2, u8g2_font_5x7_tr);
  u8g2_DrawStr(&u8g2, 1, BAR_ROWS - 1, title);
  u8g2_DrawStr(&u8g2, width - 1 - u8g2_GetStrWidth(&u8g2, battery), BAR_ROWS - 1, battery);
  u8g2_SetDrawColor(&u8g2, 1);
}

// Draw a list entry, highlighted if selected.
static void draw_row(int row, const char* text, bool highlighted) {
  int y = BAR_ROWS + 2 + row * ROW_HEIGHT;
  if (highlighted) {
    u8g2_DrawBox(&u8g2, 0, y, u8g2_GetDisplayWidth(&u8g2), ROW_HEIGHT);
    u8g2_SetDrawColor(&u8g2, 0);
  }
  u8g2_DrawStr(&u8g2, 2, y + ROW_HEIGHT - 2, text);
  u8g2_SetDrawColor(&u8g2, 1);
}

static void draw(void) {
  u8g2_ClearBuffer(&u8g2);

  if (!menu_focused) {
    // Only the status bar can be shown over the focused process, if it asks
    // for it.
    draw_bar(focused_name);
    u8g2_SendBuffer(&u8g2);
    return;
  }

  u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);
  if (page == PAGE_MAIN) {
    draw_bar("Menu");
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);
    int entries = process_count + 1;
    int first   = selected >= VISIBLE_ROWS ? selected - VISIBLE_ROWS + 1 : 0;
    for (int i = first; i < entries && i < first + VISIBLE_ROWS; i++) {
      const char* text = i < process_count ? process_names[i] : "Settings";
      draw_row(i - first, text, i == selected);
    }
  } else {
    char line[24];
    draw_bar("Settings");
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);

    snprintf(line, sizeof(line), "Brightness  %d/%d", brightness_level, BRIGHTNESS_LEVELS);
    draw_row(SETTING_BRIGHTNESS, line, selected == SETTING_BRIGHTNESS);

    uint32_t timeout = blank_timeouts_s[blank_timeout];
    if (timeout == 0) {
      snprintf(line, sizeof(line), "Blank       never");
    } else {
      snprintf(line, sizeof(line), "Blank       %lus", (unsigned long) timeout);
    }
    draw_row(SETTING_BLANK, line, selected == SETTING_BLANK);

    draw_row(SETTING_BACK, "Back", selected == SETTING_BACK);
  }

  u8g2_SendBuffer(&u8g2);
}

int main(void) {
  if (u8g2_tock_init(&u8g2) != 0) {
    printf("menu: no screen\n");
    return -1;
  }
  if (!driver_exists(FOCUS_CONTROL_DRIVER_NUM)) {
    printf("menu: no focus manager\n");
    return -1;
  }

  // Take the screen, in case the menu was restarted.
  focus_menu();
  set_brightness();

  subscribe(FOCUS_CONTROL_DRIVER_NUM, 0, focus_event, NULL);
  for (int i = 0; i < BUTTON_COUNT; i++) {
    libtock_button_notify_on_press(i, button_callback);
  }
  libtock_alarm_repeating_every_ms(1000, second_tick, NULL, &second_alarm);

  while (1) {
    if (check_focused) {
      check_focused = false;
      // Take the screen back from processes that stopped.
      if (!menu_focused) {
        int state = process_state(focused_process);
        if (state == PROCESS_STATE_STOPPED || state == PROCESS_STATE_FAULTED ||
            state == PROCESS_STATE_TERMINATED || state == PROCESS_STATE_UNKNOWN) {
          focus_menu();
        }
      }
    }

    if (battery_due) {
      battery_due = false;
      read_battery();
      redraw = true;
    }

    if (redraw && !blanked) {
      redraw = false;
      if (menu_focused) refresh_processes();
      draw();
    }

    yield();
  }
}
