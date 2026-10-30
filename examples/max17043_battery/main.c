#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <u8g2-tock.h>
#include <u8g2.h>

#include <libtock/interface/button.h>
#include <libtock/services/alarm.h>
#include <libtock/tock.h>

// The kernel's `capsules_extra::max17043` driver. It has no standardized
// interface, so the driver number is set by the board.
#define MAX17043_DRIVER_NUM 0xC0000

#define MAX17043_CMD_READ_VCELL   1
#define MAX17043_CMD_READ_SOC     2
#define MAX17043_CMD_READ_VERSION 3
#define MAX17043_CMD_READ_CONFIG  4

// Fields of the CONFIG register.
#define CONFIG_RCOMP(config) (((config) >> 8) & 0xFF)
#define CONFIG_SLEEP(config) (((config) >> 7) & 0x1)
#define CONFIG_ALRT(config)  (((config) >> 5) & 0x1)
#define CONFIG_ATHD(config)  ((config) & 0x1F)

// The kernel's focus manager control driver: the left button returns the
// screen to the menu, and the readings are redrawn as soon as the screen is
// given back to this app.
#define FOCUS_CONTROL_DRIVER_NUM 0xC0001
#define FOCUS_CONTROL_UNFOCUS    7
#define FOCUS_EVENT_FOCUSED      1
#define BUTTON_LEFT              0

// Period of the readings, in ms.
#define REFRESH_MS 2000

// Read and draw on the next pass of the main loop.
static bool refresh = true;

typedef struct {
  returncode_t ret;
  // Cell voltage in microvolts.
  uint32_t vcell_uv;
  // State of charge in 1/256 %.
  uint32_t soc;
  uint32_t version;
  uint32_t config;
} gauge_reading_t;

// Run a driver command and wait for its result.
static returncode_t max17043_command(uint32_t cmd, uint32_t* value) {
  syscall_return_t cret = command(MAX17043_DRIVER_NUM, cmd, 0, 0);
  returncode_t ret      = tock_command_return_novalue_to_returncode(cret);
  if (ret != RETURNCODE_SUCCESS) return ret;

  yield_waitfor_return_t yret = yield_wait_for(MAX17043_DRIVER_NUM, 0);
  *value = yret.data1;
  return tock_status_to_returncode((statuscode_t) yret.data0);
}

static gauge_reading_t read_gauge(void) {
  gauge_reading_t r = {0};
  r.ret = max17043_command(MAX17043_CMD_READ_VCELL, &r.vcell_uv);
  if (r.ret != RETURNCODE_SUCCESS) return r;
  r.ret = max17043_command(MAX17043_CMD_READ_SOC, &r.soc);
  if (r.ret != RETURNCODE_SUCCESS) return r;
  r.ret = max17043_command(MAX17043_CMD_READ_VERSION, &r.version);
  if (r.ret != RETURNCODE_SUCCESS) return r;
  r.ret = max17043_command(MAX17043_CMD_READ_CONFIG, &r.config);
  return r;
}

// Draw a battery outline at (x, y), filled to `percent`.
static void draw_battery(u8g2_t* u8g2, int x, int y, int w, int h, unsigned percent) {
  if (percent > 100) percent = 100;
  u8g2_DrawFrame(u8g2, x, y, w, h);
  u8g2_DrawBox(u8g2, x + w, y + h / 4, 2, h - 2 * (h / 4));
  u8g2_DrawBox(u8g2, x + 2, y + 2, ((w - 4) * percent) / 100, h - 4);
}

static void draw(u8g2_t* u8g2, gauge_reading_t* r) {
  char line[24];

  u8g2_ClearBuffer(u8g2);
  u8g2_SetFontPosBaseline(u8g2);

  if (r->ret != RETURNCODE_SUCCESS) {
    u8g2_SetFont(u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(u8g2, 0, 10, "Fuel gauge error:");
    u8g2_DrawStr(u8g2, 0, 22, tock_strrcode(r->ret));
    u8g2_SendBuffer(u8g2);
    return;
  }

  // State of charge in tenths of a percent. The gauge can report slightly
  // more than 100 %.
  unsigned soc_tenths = (r->soc * 10) / 256;
  draw_battery(u8g2, 0, 3, 30, 14, soc_tenths / 10);

  u8g2_SetFont(u8g2, u8g2_font_helvB14_tr);
  snprintf(line, sizeof(line), "%u.%u%%", soc_tenths / 10, soc_tenths % 10);
  u8g2_DrawStr(u8g2, 38, 17, line);

  u8g2_SetFont(u8g2, u8g2_font_6x10_tr);

  unsigned mv = r->vcell_uv / 1000;
  snprintf(line, sizeof(line), "Voltage %u.%03u V", mv / 1000, mv % 1000);
  u8g2_DrawStr(u8g2, 0, 30, line);

  snprintf(line, sizeof(line), "Alert   %s (<%u%%)",
           CONFIG_ALRT(r->config) ? "YES" : "no",
           32 - (unsigned) CONFIG_ATHD(r->config));
  u8g2_DrawStr(u8g2, 0, 41, line);

  snprintf(line, sizeof(line), "Sleep   %s", CONFIG_SLEEP(r->config) ? "yes" : "no");
  u8g2_DrawStr(u8g2, 0, 52, line);

  snprintf(line, sizeof(line), "RCOMP 0x%02X ver 0x%04X",
           (unsigned) CONFIG_RCOMP(r->config), (unsigned) r->version);
  u8g2_DrawStr(u8g2, 0, 63, line);

  u8g2_SendBuffer(u8g2);
}

static void refresh_tick(__attribute__ ((unused)) uint32_t now,
                         __attribute__ ((unused)) uint32_t scheduled,
                         __attribute__ ((unused)) void*    opaque) {
  refresh = true;
}

static void focus_event(int                          event,
                        __attribute__ ((unused)) int unused1,
                        __attribute__ ((unused)) int unused2,
                        __attribute__ ((unused)) void* opaque) {
  if (event == FOCUS_EVENT_FOCUSED) refresh = true;
}

static void button_callback(returncode_t ret, int button, bool pressed) {
  if (ret == RETURNCODE_SUCCESS && button == BUTTON_LEFT && pressed) {
    command(FOCUS_CONTROL_DRIVER_NUM, FOCUS_CONTROL_UNFOCUS, 0, 0);
  }
}

int main(void) {
  u8g2_t u8g2;
  libtock_alarm_t refresh_alarm;

  if (u8g2_tock_init(&u8g2) != 0) {
    printf("max17043_battery: no screen\n");
    return -1;
  }

  if (!driver_exists(MAX17043_DRIVER_NUM)) {
    printf("max17043_battery: no MAX17043 driver\n");
    u8g2_ClearBuffer(&u8g2);
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);
    u8g2_DrawStr(&u8g2, 0, 10, "No fuel gauge driver");
    u8g2_SendBuffer(&u8g2);
    return -1;
  }

  if (driver_exists(FOCUS_CONTROL_DRIVER_NUM)) {
    subscribe(FOCUS_CONTROL_DRIVER_NUM, 0, focus_event, NULL);
    if (libtock_button_exists()) libtock_button_notify_on_press(BUTTON_LEFT, button_callback);
  }
  libtock_alarm_repeating_every_ms(REFRESH_MS, refresh_tick, NULL, &refresh_alarm);

  while (1) {
    if (!refresh) {
      yield();
      continue;
    }
    refresh = false;

    gauge_reading_t r = read_gauge();
    if (r.ret == RETURNCODE_SUCCESS) {
      printf("max17043: %lu uV, SOC %lu/256 %%, version 0x%04lx, config 0x%04lx\n",
             (unsigned long) r.vcell_uv, (unsigned long) r.soc,
             (unsigned long) r.version, (unsigned long) r.config);
    } else {
      printf("max17043: read failed: %s\n", tock_strrcode(r.ret));
    }
    draw(&u8g2, &r);
  }
}
