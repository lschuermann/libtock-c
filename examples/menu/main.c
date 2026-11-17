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
#include <libtock-sync/services/alarm.h>

// The kernel's focus manager control driver.
#define FOCUS_CONTROL_DRIVER_NUM 0xC0001
#define FOCUS_CONTROL_FOCUS_PROCESS  1
#define FOCUS_CONTROL_FOCUS_MENU     2
#define FOCUS_CONTROL_SET_POWER      4
#define FOCUS_CONTROL_SET_BRIGHTNESS 5
// Focus event: the menu gained the focus, e.g., as the focused process
// returned it.
#define FOCUS_EVENT_FOCUSED 1

// The kernel's driver that lets the menu erase the whole key-value store, the
// stored data of every process.
#define KV_WIPE_DRIVER_NUM 0xC0002
#define KV_WIPE_CMD_WIPE   1
// Tries while the store is busy, e.g., with the last operation of a process
// that was just terminated, and the delay between them.
#define KV_WIPE_TRIES    20
#define KV_WIPE_RETRY_MS 50

// The kernel's MAX17043 fuel gauge driver.
#define MAX17043_DRIVER_NUM   0xC0000
#define MAX17043_CMD_READ_SOC 2

// Process states reported by the process info driver.
#define PROCESS_STATE_STOPPED    3
#define PROCESS_STATE_FAULTED    4
#define PROCESS_STATE_TERMINATED 5
#define PROCESS_STATE_UNKNOWN    0xFF

// Process state changes of the process info driver.
#define PROCESS_CMD_START     1
#define PROCESS_CMD_TERMINATE 4
#define PROCESS_CMD_BOOT      5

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
enum page { PAGE_MAIN, PAGE_SETTINGS, PAGE_CONFIRM_CLEAR };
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
static bool clear_due      = false;

// Whether the kernel lets the menu erase the key-value store, and the outcome
// of the last time it did, shown on the settings page until the next press.
static bool kv_wipe_available;
static const char* clear_notice;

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
  int state = process_state(process_id);
  if (state == PROCESS_STATE_STOPPED) {
    // Start the process.
    libtock_process_info_set_process_state(process_id, PROCESS_CMD_START);
  } else if (state == PROCESS_STATE_TERMINATED) {
    // Restart a process that exited (or was terminated by clearing the
    // storage), rather than focusing one that cannot draw.
    libtock_process_info_set_process_state(process_id, PROCESS_CMD_BOOT);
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

// Settings page entries. "Clear storage" is skipped if the kernel does not
// offer it.
enum { SETTING_BRIGHTNESS, SETTING_BLANK, SETTING_CLEAR, SETTING_BACK, SETTING_COUNT };

static int setting_step(int from, int step) {
  int next = (from + SETTING_COUNT + step) % SETTING_COUNT;
  if (next == SETTING_CLEAR && !kv_wipe_available) {
    next = (next + SETTING_COUNT + step) % SETTING_COUNT;
  }
  return next;
}

// The confirmation prompt for clearing the storage: right clears it, any
// other button returns to the settings.
static void confirm_clear_button(int button) {
  page = PAGE_SETTINGS;
  if (button == BUTTON_RIGHT) clear_due = true;
}

// Terminates the other processes, erases the key-value store, and boots the
// processes that were running again. Terminating them first keeps them from
// writing back data they hold in memory, and they start over without it.
// Stopped processes stay terminated until they are selected.
static void clear_storage(void) {
  bool restart[MAX_PROCESSES] = {false};
  refresh_processes();
  for (int i = 0; i < process_count; i++) {
    int state = process_state(process_ids[i]);
    if (state == PROCESS_STATE_TERMINATED || state == PROCESS_STATE_FAULTED ||
        state == PROCESS_STATE_UNKNOWN) {
      continue;
    }
    restart[i] = state != PROCESS_STATE_STOPPED;
    libtock_process_info_set_process_state(process_ids[i], PROCESS_CMD_TERMINATE);
  }

  returncode_t ret = RETURNCODE_EBUSY;
  for (int tries = 0; tries < KV_WIPE_TRIES && ret == RETURNCODE_EBUSY; tries++) {
    if (tries > 0) libtocksync_alarm_delay_ms(KV_WIPE_RETRY_MS);
    ret = tock_command_return_novalue_to_returncode(command(KV_WIPE_DRIVER_NUM, KV_WIPE_CMD_WIPE, 0, 0));
  }
  if (ret == RETURNCODE_SUCCESS) {
    yield_waitfor_return_t yret = yield_wait_for(KV_WIPE_DRIVER_NUM, 0);
    ret = tock_status_to_returncode((statuscode_t) yret.data0);
  }
  printf("menu: clearing the storage %s (%d)\n", ret == RETURNCODE_SUCCESS ? "succeeded" : "failed", ret);
  clear_notice = ret == RETURNCODE_SUCCESS ? "Storage cleared" : "Clearing failed";

  for (int i = 0; i < process_count; i++) {
    if (restart[i]) libtock_process_info_set_process_state(process_ids[i], PROCESS_CMD_BOOT);
  }
}

static void settings_page_button(int button) {
  int delta = 0;
  clear_notice = NULL;
  switch (button) {
    case BUTTON_UP:
      selected = setting_step(selected, -1);
      return;
    case BUTTON_DOWN:
      selected = setting_step(selected, 1);
      return;
    case BUTTON_LEFT:
      if (selected == SETTING_BACK || selected == SETTING_CLEAR) {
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
      if (selected == SETTING_CLEAR) {
        page = PAGE_CONFIRM_CLEAR;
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
  } else if (page == PAGE_CONFIRM_CLEAR) {
    confirm_clear_button(button);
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
  } else if (page == PAGE_CONFIRM_CLEAR) {
    int width = u8g2_GetDisplayWidth(&u8g2);
    draw_bar("Clear storage?");
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(&u8g2, 0, BAR_ROWS + 12, "Erases the stored");
    u8g2_DrawStr(&u8g2, 0, BAR_ROWS + 22, "data of all apps,");
    u8g2_DrawStr(&u8g2, 0, BAR_ROWS + 32, "e.g. BLE bonds. Apps");
    u8g2_DrawStr(&u8g2, 0, BAR_ROWS + 42, "restart.");
    u8g2_DrawStr(&u8g2, 0, BAR_ROWS + 54, "<no");
    u8g2_DrawStr(&u8g2, width - u8g2_GetStrWidth(&u8g2, ">yes"), BAR_ROWS + 54, ">yes");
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

    if (kv_wipe_available) {
      draw_row(SETTING_CLEAR, clear_notice ? clear_notice : "Clear storage", selected == SETTING_CLEAR);
    }
    // Without "Clear storage", "Back" moves up into its row.
    int back_row = kv_wipe_available ? SETTING_BACK : SETTING_CLEAR;
    draw_row(back_row, "Back", selected == SETTING_BACK);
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

  kv_wipe_available = driver_exists(KV_WIPE_DRIVER_NUM);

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

    if (clear_due) {
      clear_due = false;
      // Shown while the processes restart and the flash is erased.
      u8g2_ClearBuffer(&u8g2);
      draw_bar("Settings");
      u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);
      u8g2_DrawStr(&u8g2, 0, BAR_ROWS + 20, "Clearing storage...");
      u8g2_SendBuffer(&u8g2);
      clear_storage();
      redraw = true;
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
