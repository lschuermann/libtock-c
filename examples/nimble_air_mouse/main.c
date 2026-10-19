// BLE HID "air mouse": moves the pointer of a paired host with the board's
// gyroscope while the BOOT button is held.
//
// The device is always connectable and accepts any pairing request (Just
// Works, no I/O). It exposes a single HID-over-GATT service with a relative
// mouse report. Every TICK_MS it reads the button, the gyroscope and the
// accelerometer. While the button is pressed, it sends the rotation since the
// last tick as pointer motion.
//
// While the button is released, the gyroscope's zero-rate offset is measured
// continuously from short windows of samples: whenever the board rests, and
// otherwise from the average of the quiet windows of the last few seconds. No motion is
// sent until the first such window, so moving the board at boot does not skew
// the offset. While the button is held, the offset is left alone, so the
// pointer only ever follows the board.
//
// The rotation is split along gravity: rotation around the vertical moves the
// pointer left/right, rotation around the horizontal axis across the pointing
// direction moves it up/down. This keeps the mapping the same however the
// board is rolled in the hand. Gravity is tracked by turning it along with the
// gyroscope. While the button is released and the board is nearly still, the
// accelerometer corrects it, and through it the offset.
//
// Up to a fast swing, the pointer moves in proportion to the rotation, so
// turning the board back by the same angle returns it to the same spot,
// however fast either way. Only fast swings get extra reach.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <libtock-sync/sensors/ninedof.h>
#include <libtock/interface/button.h>

#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

void ble_store_config_init(void);

// Packets the controller can still accept, from NimBLE's host flow control.
// Not in a public header; read only for the debug output.
extern uint16_t ble_hs_hci_avail_pkts;
// ACL packets sent to the controller and reported done by it, counted by the
// NimBLE port (nimble/port/transport_tock.c).
extern uint32_t tock_hci_acl_sent;
extern uint32_t tock_hci_acl_completed;

#define DEVICE_NAME "Tock Air Mouse"
#define APPEARANCE_MOUSE 0x03C2

// Sampling and report period. 15 ms is a common HID connection interval.
#define TICK_MS 15
// Longest gap between two ticks that is turned into motion, in ms. Rotation
// during a longer stall is partly lost rather than sent as a jump.
#define MAX_DT_MS 50

// The gyroscope offset is estimated from windows of REST_TICKS samples. A
// window's spread is the largest range of any gyroscope axis (milli-degrees
// per second); windows in which an accelerometer axis varies by more than
// REST_ACCEL_MG (milli-g) are not used at all, as the board turned or was
// shaken. The spread does not depend on the current offset, so even a badly
// wrong offset is corrected.
#define REST_TICKS 16
#define REST_ACCEL_MG 50
// A window with at most this spread is a rest and is used at once.
#define REST_GYRO_MDPS 2000
// Without a rest for HISTORY_WINDOWS windows (e.g. while held in the hand
// during a talk), the average of those with a spread of at most
// QUIET_GYRO_MDPS is used instead, if there are at least QUIET_MIN_WINDOWS.
#define HISTORY_WINDOWS 8
#define QUIET_GYRO_MDPS 10000
#define QUIET_MIN_WINDOWS 4
// After the first window used, a rest moves the offset 1/REST_BLEND of the way
// towards its mean. A hand is never still: over a few seconds it may turn by
// a few degrees, one way or another. But it cannot keep turning the same way,
// and the offset only changes slowly (with temperature), so averages of quiet
// windows are blended over about a minute for the hand's motion to cancel
// out. Until there are QUIET_BLEND of them, the offset is simply their running
// average, so it settles within a few seconds of boot; after that, each moves
// it 1/QUIET_BLEND of the way.
//
// Until then, the first BOOT_WINDOWS windows are averaged into the offset
// however much the board moves, so the pointer works from the start, if
// imprecisely. The first average of quiet windows replaces that guess.
#define REST_BLEND 2
#define QUIET_BLEND 32
#define BOOT_WINDOWS 5
// A window that moves the offset by more than this (mdps) on any axis is
// reported.
#define REST_REPORT_MDPS 300

// Pointer counts per degree of rotation. Rotation above BOOST_DPS (degrees per
// second) gets another BOOST_GAIN counts per degree on top.
#define GAIN 20.0f
#define BOOST_DPS 100.0f
#define BOOST_GAIN 20.0f
// Rotation slower than this (degrees per second) is left out, as what
// remains of the gyroscope's offset error. It also drops a slow movement's
// share of the motion, so it is kept small.
#define DEADZONE_DPS 0.5f
// Up/down rotation relative to left/right. Wrists flex up and down faster and
// more jerkily than they turn sideways, and screens are wider than tall.
#define Y_SCALE 0.8f

// While the button is released, the accelerometer corrects the gravity
// estimate, and through it the gyroscope offset around the horizontal axes,
// i.e. the axis that moves the pointer up and down. TILT_KP (1/s) turns the estimate towards the
// accelerometer, TILT_KI (1/s^2) moves the offset by the remaining error.
// The accelerometer is only trusted while the board turns slower than
// TILT_TRUST_DPS and measures within TILT_TRUST_MG of 1 g, as otherwise the
// hand's acceleration (and the IMU swinging around the wrist) dominates.
#define TILT_KP 1.0f
#define TILT_KI 0.25f
#define TILT_TRUST_DPS 5.0f
#define TILT_TRUST_MG 30
// Milli-degrees to radians.
#define MDEG_TO_RAD (3.14159265f / 180000.0f)

// The board axis that points at the screen: the one the USB connector points
// along, away from the user.
static const float forward[3] = {0, 1, 0};

// Report map: three buttons (always released, but hosts only treat a device
// with buttons as a mouse) and relative 8-bit X and Y. No report ID.
static const uint8_t report_map[] = {
  0x05, 0x01, // Usage Page (Generic Desktop)
  0x09, 0x02, // Usage (Mouse)
  0xA1, 0x01, // Collection (Application)
  0x09, 0x01, //   Usage (Pointer)
  0xA1, 0x00, //   Collection (Physical)
  0x05, 0x09, //     Usage Page (Button)
  0x19, 0x01, //     Usage Minimum (1)
  0x29, 0x03, //     Usage Maximum (3)
  0x15, 0x00, //     Logical Minimum (0)
  0x25, 0x01, //     Logical Maximum (1)
  0x95, 0x03, //     Report Count (3)
  0x75, 0x01, //     Report Size (1)
  0x81, 0x02, //     Input (Data, Variable, Absolute)
  0x95, 0x01, //     Report Count (1)
  0x75, 0x05, //     Report Size (5)
  0x81, 0x03, //     Input (Constant): padding
  0x05, 0x01, //     Usage Page (Generic Desktop)
  0x09, 0x30, //     Usage (X)
  0x09, 0x31, //     Usage (Y)
  0x15, 0x81, //     Logical Minimum (-127)
  0x25, 0x7F, //     Logical Maximum (127)
  0x75, 0x08, //     Report Size (8)
  0x95, 0x02, //     Report Count (2)
  0x81, 0x06, //     Input (Data, Variable, Relative)
  0xC0,       //   End Collection
  0xC0,       // End Collection
};

// bcdHID 1.11, country code 0, flags: normally connectable.
static const uint8_t hid_info[] = {0x11, 0x01, 0x00, 0x02};
// Report ID 0 (the map has none), report type 1 (input).
static const uint8_t report_reference[] = {0x00, 0x01};

static uint8_t own_addr_type;
static uint16_t input_report_handle;
static uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
static bool notify_enabled;

// The gyroscope's zero-rate offset, in mdps.
static float gyro_bias[3];
// Set by the first window used. Until then gyro_bias is unknown.
static bool calibrated;
// Windows averaged into the guessed offset at boot.
static int boot_used;
// Averages of quiet windows the offset is based on, up to QUIET_BLEND; a rest
// counts for QUIET_BLEND. While 0, the offset is at most a guess, which the
// first average replaces.
static int quiet_used;
// The current window: samples so far, the gyroscope sum, and the range of
// each gyroscope and accelerometer axis.
static int rest_n;
static int rest_sum[3], rest_gmin[3], rest_gmax[3], rest_amin[3], rest_amax[3];
// Windows since the last one used, and the number and sum of the means of
// the quiet ones among them.
static int history_n;
static int quiet_n;
static int quiet_sum[3];
// The direction of gravity in board coordinates, as a unit vector (zero until
// the first sample). Like the accelerometer at rest, it points up.
static float gravity[3];
// Fractions of a pointer count not yet sent.
static float acc_x, acc_y;
static bool was_pressed;
static struct ble_npl_callout tick_callout;

// Debug statistics, printed and reset once per second while pressed.
static int stat_ticks, stat_reports, stat_failed, stat_dx, stat_dy, stat_repeats, stat_errors;
static uint32_t stat_since;
// Slowest gyroscope read, accelerometer read and notify in this window, in ms.
static uint32_t stat_max_gyro, stat_max_accel, stat_max_notify;
// The previous raw gyroscope sample, to detect a sensor that stopped updating.
static int last_raw[3];
static uint32_t last_tick;

// Anything that blocks the tick for longer than this is reported at once.
#define SLOW_MS 50

// Debug: the link's health, printed once per second while connected. A link
// that holds packets in the controller without completing any for STALL_MS
// is reported at once, and again when it recovers.
#define STALL_MS 100
// Start of the current one-second window, and the completed count then.
static uint32_t link_since, link_since_completed;
// Packets that earlier connections left uncompleted (see tock_hci_acl_sent).
static uint32_t link_lost;
// The completed count when it last changed (or when nothing was held), and
// when that was.
static uint32_t link_completed, link_progress_at;
static bool link_stalled;
// The controller's channel map, channel 0 in bit 0 of the first byte.
static uint8_t link_chan_map[5];

static void advertise(void);

// A readable HID attribute: its value, and a name for the debug output.
struct hid_attr {
  const char* name;
  const uint8_t* data;
  uint16_t len;
};

static const uint8_t idle_report[3] = {0};

static const struct hid_attr attr_info   = {"HID information", hid_info, sizeof(hid_info)};
static const struct hid_attr attr_map    = {"report map", report_map, sizeof(report_map)};
static const struct hid_attr attr_ctrl   = {"HID control point", NULL, 0};
static const struct hid_attr attr_report = {"input report", idle_report, sizeof(idle_report)};
static const struct hid_attr attr_ref    = {"report reference", report_reference,
  sizeof(report_reference)};

static int hid_access(uint16_t conn __attribute__((unused)),
                      uint16_t attr_handle __attribute__((unused)),
                      struct ble_gatt_access_ctxt* ctxt, void* arg) {
  const struct hid_attr* attr = arg;

  switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
    case BLE_GATT_ACCESS_OP_READ_DSC:
      printf("[mouse] host reads %s\n", attr->name);
      return os_mbuf_append(ctxt->om, attr->data, attr->len) == 0
             ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;

    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
      uint8_t value = 0;
      os_mbuf_copydata(ctxt->om, 0, 1, &value);
      // 0 = suspend, 1 = exit suspend. Nothing to do either way.
      printf("[mouse] host writes %s: %u\n", attr->name, value);
      return 0;
    }

    default:
      return BLE_ATT_ERR_UNLIKELY;
  }
}

static const struct ble_gatt_svc_def services[] = {
  {
    .type = BLE_GATT_SVC_TYPE_PRIMARY,
    .uuid = BLE_UUID16_DECLARE(0x1812), // Human Interface Device
    .characteristics = (struct ble_gatt_chr_def[]) {
      {
        .uuid      = BLE_UUID16_DECLARE(0x2A4A), // HID Information
        .access_cb = hid_access,
        .arg       = (void*)&attr_info,
        .flags     = BLE_GATT_CHR_F_READ,
      },
      {
        .uuid      = BLE_UUID16_DECLARE(0x2A4B), // Report Map
        .access_cb = hid_access,
        .arg       = (void*)&attr_map,
        .flags     = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC,
      },
      {
        .uuid      = BLE_UUID16_DECLARE(0x2A4C), // HID Control Point
        .access_cb = hid_access,
        .arg       = (void*)&attr_ctrl,
        .flags     = BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC,
      },
      {
        .uuid        = BLE_UUID16_DECLARE(0x2A4D), // Report
        .access_cb   = hid_access,
        .arg         = (void*)&attr_report,
        .val_handle  = &input_report_handle,
        .flags       = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
        .descriptors = (struct ble_gatt_dsc_def[]) {
          {
            .uuid      = BLE_UUID16_DECLARE(0x2908), // Report Reference
            .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
            .access_cb = hid_access,
            .arg       = (void*)&attr_ref,
          },
          { 0 },
        },
      },
      { 0 },
    },
  },
  { 0 },
};

static float dot(const float a[3], const float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// Normalizes `v` in place. Returns false if it is too short to have a
// direction.
static bool normalize(float v[3]) {
  float len = sqrtf(dot(v, v));
  if (len < 1e-3f) return false;
  for (int i = 0; i < 3; i++) v[i] /= len;
  return true;
}

static void cross(const float a[3], const float b[3], float out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

// Moves the gyroscope offset 1/`blend` of the way towards `mean`, the mean of
// quiet windows, or sets it if there is none yet.
static void use_window(const int mean[3], int blend, const char* what) {
  if (!calibrated) {
    for (int i = 0; i < 3; i++) gyro_bias[i] = mean[i];
    calibrated = true;
    printf("[mouse] gyroscope calibrated from %s: offset x=%d y=%d z=%d mdps\n", what,
           (int)gyro_bias[0], (int)gyro_bias[1], (int)gyro_bias[2]);
    return;
  }
  bool large = false;
  for (int i = 0; i < 3; i++) {
    float shift   = (mean[i] - gyro_bias[i]) / blend;
    gyro_bias[i] += shift;
    if (fabsf(shift) > REST_REPORT_MDPS) large = true;
  }
  if (large) {
    printf("[mouse] gyroscope offset moved by %s: x=%d y=%d z=%d mdps\n", what,
           (int)gyro_bias[0], (int)gyro_bias[1], (int)gyro_bias[2]);
  }
}

// Starts the rest windows and the history over.
static void rest_reset(void) {
  rest_n       = 0;
  history_n    = 0;
  quiet_n      = 0;
  for (int i = 0; i < 3; i++) quiet_sum[i] = 0;
}

// Adds the raw gyroscope sample `g` and accelerometer sample `a` to the
// current window. A full window that rested refines the gyroscope offset at
// once; otherwise the average of the quiet windows of the recent history
// does, once HISTORY_WINDOWS have passed without a rest.
static void rest_update(const int g[3], const int a[3]) {
  if (rest_n == 0) {
    for (int i = 0; i < 3; i++) {
      rest_sum[i]  = 0;
      rest_gmin[i] = rest_gmax[i] = g[i];
      rest_amin[i] = rest_amax[i] = a[i];
    }
  }
  for (int i = 0; i < 3; i++) {
    rest_sum[i] += g[i];
    if (g[i] < rest_gmin[i]) rest_gmin[i] = g[i];
    if (g[i] > rest_gmax[i]) rest_gmax[i] = g[i];
    if (a[i] < rest_amin[i]) rest_amin[i] = a[i];
    if (a[i] > rest_amax[i]) rest_amax[i] = a[i];
  }
  if (++rest_n < REST_TICKS) return;
  rest_n = 0;

  int spread = 0, accel_spread = 0, mean[3];
  for (int i = 0; i < 3; i++) {
    if (rest_gmax[i] - rest_gmin[i] > spread) spread = rest_gmax[i] - rest_gmin[i];
    if (rest_amax[i] - rest_amin[i] > accel_spread) accel_spread = rest_amax[i] - rest_amin[i];
    mean[i] = rest_sum[i] / REST_TICKS;
  }
  if (accel_spread <= REST_ACCEL_MG && spread <= REST_GYRO_MDPS) {
    use_window(mean, REST_BLEND, "a rest");
    quiet_used = QUIET_BLEND;
    boot_used  = BOOT_WINDOWS;
    rest_reset();
    return;
  }
  if (quiet_used == 0 && boot_used < BOOT_WINDOWS) {
    boot_used++;
    use_window(mean, boot_used, "motion at boot (a guess)");
  }
  if (accel_spread <= REST_ACCEL_MG && spread <= QUIET_GYRO_MDPS) {
    quiet_n++;
    for (int i = 0; i < 3; i++) quiet_sum[i] += mean[i];
  }
  if (++history_n < HISTORY_WINDOWS) return;
  if (quiet_n >= QUIET_MIN_WINDOWS) {
    for (int i = 0; i < 3; i++) mean[i] = quiet_sum[i] / quiet_n;
    if (quiet_used < QUIET_BLEND) quiet_used++;
    use_window(mean, quiet_used, "recent quiet motion");
  }
  rest_reset();
}

// Turns the gravity estimate against the offset-corrected rotation rate `g`
// (mdps) over `dt` seconds, as the board turns under it. Unless `locked`,
// where the estimate and the accelerometer reading `a` (mg) disagree, the
// rotation is corrected to turn the estimate towards `a`, and the gyroscope
// offset is corrected by the integral of that disagreement.
static void track_gravity(const int g[3], const int a[3], float dt, bool locked) {
  float down[3] = {a[0], a[1], a[2]};
  float a_len   = sqrtf(dot(down, down));
  if (!normalize(down)) return;
  if (dot(gravity, gravity) < 0.5f) {
    for (int i = 0; i < 3; i++) gravity[i] = down[i];
    return;
  }

  // Rotation rate in rad/s.
  float w[3] = {g[0] * MDEG_TO_RAD, g[1] * MDEG_TO_RAD, g[2] * MDEG_TO_RAD};
  if (!locked && sqrtf(dot(w, w)) < TILT_TRUST_DPS * 1000 * MDEG_TO_RAD && fabsf(a_len - 1000) < TILT_TRUST_MG) {
    // The rotation (axis times the sine of the angle) that turns the estimate
    // onto `a`. A turn of the board by w moves the estimate by gravity x w,
    // so adding `err` to w moves it towards `a`.
    float err[3];
    cross(down, gravity, err);
    for (int i = 0; i < 3; i++) {
      w[i] += TILT_KP * err[i];
      if (calibrated) gyro_bias[i] -= TILT_KI * err[i] * dt / MDEG_TO_RAD;
    }
  }

  float turn[3] = {w[0] * dt, w[1] * dt, w[2] * dt};
  float moved[3];
  cross(gravity, turn, moved);
  for (int i = 0; i < 3; i++) gravity[i] += moved[i];
  normalize(gravity);
}

// Finds the pointer's axes in board coordinates: `across`, horizontal and at
// a right angle to `forward`, and `turn`, the vertical tilted along with
// `forward`. Rotation around `turn` turns `forward` left or right (yaw),
// rotation around `across` up or down (pitch); rotation around `forward`
// itself (roll) does neither. Returns false if gravity is unknown or the board
// points straight up or down.
static bool pointer_axes(float across[3], float turn[3]) {
  cross(gravity, forward, across);
  if (!normalize(across)) return false;
  cross(forward, across, turn);
  return true;
}

// Adds the yaw and pitch rates (mdps) over `dt` seconds to the pointer
// motion. The boost applies to the combined speed, so the direction is kept.
static void add_rotation(float yaw, float pitch, float dt) {
  pitch      *= Y_SCALE;
  float speed = sqrtf(yaw * yaw + pitch * pitch) / 1000;
  if (speed <= DEADZONE_DPS) return;
  // Subtracting the dead zone and the boost threshold, rather than switching
  // the gain at them, avoids a jump when the speed crosses them.
  float counts = GAIN * (speed - DEADZONE_DPS);
  if (speed > BOOST_DPS) counts += BOOST_GAIN * (speed - BOOST_DPS);
  // Counts per mdps of the (yaw, pitch) vector. Turning `forward` towards
  // `across` (positive yaw) moves the pointer left.
  float scale = counts * dt / (speed * 1000);
  acc_x -= yaw * scale;
  acc_y += pitch * scale;
}

// Takes the whole pointer counts from the accumulated motion, keeping the
// fractions for the next tick.
static void take_counts(int* dx, int* dy) {
  *dx    = (int)acc_x;
  *dy    = (int)acc_y;
  acc_x -= *dx;
  acc_y -= *dy;
  // Motion beyond one report's range is dropped, so it cannot pile up and
  // keep the pointer moving after the board stops.
  if (*dx > 127) *dx = 127;
  if (*dx < -127) *dx = -127;
  if (*dy > 127) *dy = 127;
  if (*dy < -127) *dy = -127;
}

// Returns the milliseconds since `t0`, and reports them if `what` was slow.
static uint32_t took(const char* what, uint32_t t0) {
  uint32_t ms = ble_npl_time_get() - t0;
  if (ms > SLOW_MS) printf("[mouse] slow: %s took %lu ms\n", what, (unsigned long)ms);
  return ms;
}

static uint32_t link_held(void) {
  return tock_hci_acl_sent - tock_hci_acl_completed - link_lost;
}

static void link_start(void) {
  link_lost            = tock_hci_acl_sent - tock_hci_acl_completed;
  link_since           = link_progress_at = ble_npl_time_get();
  link_since_completed = link_completed = tock_hci_acl_completed;
  link_stalled         = false;
  memset(link_chan_map, 0, sizeof(link_chan_map));
}

static int count_channels(const uint8_t map[5]) {
  int n = 0;
  for (int i = 0; i < 37; i++) n += (map[i / 8] >> (i % 8)) & 1;
  return n;
}

// Prints the controller's RSSI and channel map. A change of the channel map is
// printed on its own line, as the central changes it without telling the
// host.
static void link_print(const char* what) {
  int8_t rssi = 0;
  int rc_rssi = ble_gap_conn_rssi(conn_handle, &rssi);
  uint8_t map[5];
  int rc_map = ble_hs_hci_read_chan_map(conn_handle, map);
  if (rc_map == 0 && memcmp(map, link_chan_map, sizeof(map)) != 0) {
    printf("[link] channel map %02x%02x%02x%02x%02x (%d channels), was %02x%02x%02x%02x%02x\n",
           map[4], map[3], map[2], map[1], map[0], count_channels(map), link_chan_map[4],
           link_chan_map[3], link_chan_map[2], link_chan_map[1], link_chan_map[0]);
    memcpy(link_chan_map, map, sizeof(map));
  }
  printf("[link] %s: rssi %d dBm%s, %d channels%s, %lu packets in the controller, "
         "NimBLE sees %u free\n",
         what, rssi, rc_rssi == 0 ? "" : " (read failed)", count_channels(link_chan_map),
         rc_map == 0 ? "" : " (read failed)", (unsigned long)link_held(), ble_hs_hci_avail_pkts);
}

// Detects stalls and prints the once-per-second report. Runs every tick while
// connected.
static void link_check(void) {
  if (conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
  uint32_t now = ble_npl_time_get();
  if (tock_hci_acl_completed != link_completed || link_held() == 0) {
    if (link_stalled) {
      printf("[link] packets complete again after %lu ms\n",
             (unsigned long)(now - link_progress_at));
      link_stalled = false;
    }
    link_completed   = tock_hci_acl_completed;
    link_progress_at = now;
  } else if (!link_stalled && now - link_progress_at >= STALL_MS) {
    link_stalled = true;
    printf("[link] no packet completed for %lu ms\n", (unsigned long)(now - link_progress_at));
    link_print("stalled");
  }
  if (now - link_since >= 1000) {
    printf("[link] %lu ms: %lu packets completed\n", (unsigned long)(now - link_since),
           (unsigned long)(tock_hci_acl_completed - link_since_completed));
    link_print("now");
    link_since           = now;
    link_since_completed = tock_hci_acl_completed;
  }
}

static void tick(struct ble_npl_event* ev __attribute__((unused))) {
  ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(TICK_MS));
  link_check();

  uint32_t now   = ble_npl_time_get();
  uint32_t dt_ms = last_tick == 0 ? TICK_MS : now - last_tick;
  if (dt_ms > TICK_MS + SLOW_MS) {
    printf("[mouse] slow: %lu ms since the last tick\n", (unsigned long)dt_ms);
  }
  last_tick = now;
  if (dt_ms > MAX_DT_MS) dt_ms = MAX_DT_MS;
  float dt = dt_ms / 1000.0f;

  int pressed = 0;
  libtock_button_read(0, &pressed);
  if (pressed != was_pressed) {
    was_pressed = pressed;
    rest_reset();
    acc_x       = acc_y = 0;
    printf("[mouse] BOOT button %s%s%s\n", pressed ? "pressed" : "released",
           pressed && !calibrated ? " (gyroscope not calibrated, waiting for the board to rest)" : "",
           pressed && !notify_enabled ? " (no host subscribed, not sending)" : "");
    if (pressed) {
      printf("[mouse] gyro offset x=%d y=%d z=%d mdps, up x=%d y=%d z=%d (1/1000)\n",
             (int)gyro_bias[0], (int)gyro_bias[1], (int)gyro_bias[2],
             (int)(gravity[0] * 1000), (int)(gravity[1] * 1000), (int)(gravity[2] * 1000));
      stat_since = ble_npl_time_get();
    }
  }

  int g[3], a[3];
  uint32_t t0     = ble_npl_time_get();
  returncode_t rc = libtocksync_ninedof_read_gyroscope(&g[0], &g[1], &g[2]);
  uint32_t ms     = took("gyroscope read", t0);
  if (ms > stat_max_gyro) stat_max_gyro = ms;
  if (rc == RETURNCODE_SUCCESS) {
    t0 = ble_npl_time_get();
    rc = libtocksync_ninedof_read_accelerometer(&a[0], &a[1], &a[2]);
    ms = took("accelerometer read", t0);
    if (ms > stat_max_accel) stat_max_accel = ms;
  }
  if (rc != RETURNCODE_SUCCESS) {
    printf("[mouse] IMU read failed: %d\n", rc);
    return;
  }
  // The driver reports a failed I2C transfer as an all-zero reading. The
  // accelerometer always measures gravity, so it is never all zero.
  if ((g[0] == 0 && g[1] == 0 && g[2] == 0) || (a[0] == 0 && a[1] == 0 && a[2] == 0)) {
    stat_errors++;
    return;
  }
  if (g[0] == last_raw[0] && g[1] == last_raw[1] && g[2] == last_raw[2]) stat_repeats++;
  if (!pressed) rest_update(g, a);
  for (int i = 0; i < 3; i++) {
    last_raw[i] = g[i];
    g[i]       -= (int)gyro_bias[i];
  }
  track_gravity(g, a, dt, pressed);

  if (!pressed || !calibrated) {
    stat_repeats = 0;
    return;
  }

  float across[3], turn[3];
  if (!pointer_axes(across, turn)) return;
  float w[3]  = {g[0], g[1], g[2]};
  float yaw   = dot(w, turn);
  float pitch = dot(w, across);
  add_rotation(yaw, pitch, dt);
  int dx, dy;
  take_counts(&dx, &dy);

  if (notify_enabled && (dx != 0 || dy != 0)) {
    uint8_t report[3] = {0, (uint8_t)(int8_t)dx, (uint8_t)(int8_t)dy};
    t0 = ble_npl_time_get();
    struct os_mbuf* om = ble_hs_mbuf_from_flat(report, sizeof(report));
    // Out of buffers or a full queue only drops this tick's motion.
    if (om && ble_gatts_notify_custom(conn_handle, input_report_handle, om) == 0) {
      stat_reports++;
      stat_dx += dx;
      stat_dy += dy;
    } else {
      stat_failed++;
    }
    ms = took("notify", t0);
    if (ms > stat_max_notify) stat_max_notify = ms;
  }

  stat_ticks++;
  uint32_t window = ble_npl_time_get() - stat_since;
  if (window >= 1000) {
    t0 = ble_npl_time_get();
    printf("[mouse] %lu ms: %d ticks, %d repeated gyro samples, %d zero readings; gyro x=%d y=%d z=%d, "
           "yaw=%d pitch=%d mdps; sent %d reports (dx=%d dy=%d), %d failed; "
           "controller bufs %u, mbufs %d; max ms: gyro %lu accel %lu notify %lu\n",
           (unsigned long)window, stat_ticks, stat_repeats, stat_errors, g[0], g[1], g[2], (int)yaw,
           (int)pitch, stat_reports, stat_dx, stat_dy, stat_failed, ble_hs_hci_avail_pkts,
           os_msys_num_free(), (unsigned long)stat_max_gyro, (unsigned long)stat_max_accel,
           (unsigned long)stat_max_notify);
    took("printf", t0);
    stat_ticks    = stat_reports = stat_failed = stat_dx = stat_dy = stat_repeats = stat_errors = 0;
    stat_max_gyro = stat_max_accel = stat_max_notify = 0;
    stat_since    = ble_npl_time_get();
  }
}

static void print_conn(const char* what, uint16_t handle) {
  struct ble_gap_conn_desc desc;
  if (ble_gap_conn_find(handle, &desc) != 0) return;
  const uint8_t* a = desc.peer_id_addr.val;
  printf("[mouse] %s: peer %02x:%02x:%02x:%02x:%02x:%02x, interval %u.%02u ms, latency %u, "
         "timeout %u ms, encrypted=%d bonded=%d\n",
         what, a[5], a[4], a[3], a[2], a[1], a[0], desc.conn_itvl * 5 / 4,
         (desc.conn_itvl * 125) % 100, desc.conn_latency, desc.supervision_timeout * 10,
         desc.sec_state.encrypted, desc.sec_state.bonded);
}

static int gap_event(struct ble_gap_event* event, void* arg __attribute__((unused))) {
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT: {
      if (event->connect.status != 0) {
        printf("[mouse] connection failed; status=%d\n", event->connect.status);
        advertise();
        break;
      }
      conn_handle = event->connect.conn_handle;
      print_conn("connected", conn_handle);
      link_start();
      // Ask the host to pair (or to re-encrypt if it is already bonded), so
      // the encrypted HID attributes are readable without a failed access
      // first.
      int rc = ble_gap_security_initiate(conn_handle);
      if (rc != 0) printf("[mouse] security_initiate failed: %d\n", rc);
      // Ask for a short connection interval for smooth motion. The host
      // decides.
      struct ble_gap_upd_params params = {
        .itvl_min = 6,             // 7.5 ms
        .itvl_max = 12,            // 15 ms
        .latency  = 0,
        .supervision_timeout = 400, // 4 s
      };
      rc = ble_gap_update_params(conn_handle, &params);
      if (rc != 0) printf("[mouse] update_params failed: %d\n", rc);
      break;
    }

    case BLE_GAP_EVENT_DISCONNECT:
      printf("[mouse] disconnected; reason=0x%x\n", event->disconnect.reason);
      conn_handle    = BLE_HS_CONN_HANDLE_NONE;
      notify_enabled = false;
      advertise();
      break;

    case BLE_GAP_EVENT_CONN_UPDATE:
      if (event->conn_update.status == 0) {
        print_conn("connection updated", event->conn_update.conn_handle);
      } else {
        printf("[mouse] connection update failed; status=%d\n", event->conn_update.status);
      }
      break;

    case BLE_GAP_EVENT_ENC_CHANGE:
      if (event->enc_change.status == 0) {
        print_conn("encryption on", event->enc_change.conn_handle);
      } else {
        printf("[mouse] encryption failed; status=%d\n", event->enc_change.status);
      }
      break;

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
      // The host lost its keys (or still has some from before this device
      // rebooted and lost its own); forget ours and pair again.
      struct ble_gap_conn_desc desc;
      ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc);
      printf("[mouse] host pairs again; dropping the old bond\n");
      ble_store_util_delete_peer(&desc.peer_id_addr);
      return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    case BLE_GAP_EVENT_SUBSCRIBE:
      if (event->subscribe.attr_handle == input_report_handle) {
        notify_enabled = event->subscribe.cur_notify;
        printf("[mouse] host %s input reports\n",
               notify_enabled ? "subscribed to" : "unsubscribed from");
      }
      break;

    case BLE_GAP_EVENT_MTU:
      printf("[mouse] mtu=%d\n", event->mtu.value);
      break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
      advertise();
      break;

    default:
      break;
  }
  return 0;
}

static void advertise(void) {
  struct ble_hs_adv_fields fields;
  memset(&fields, 0, sizeof(fields));
  fields.flags      = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  fields.appearance = APPEARANCE_MOUSE;
  fields.appearance_is_present = 1;
  fields.uuids16             = (ble_uuid16_t[]) { BLE_UUID16_INIT(0x1812) };
  fields.num_uuids16         = 1;
  fields.uuids16_is_complete = 1;
  fields.name             = (uint8_t*)DEVICE_NAME;
  fields.name_len         = strlen(DEVICE_NAME);
  fields.name_is_complete = 1;

  int rc = ble_gap_adv_set_fields(&fields);
  if (rc != 0) {
    printf("[mouse] adv_set_fields failed: %d\n", rc);
    return;
  }

  struct ble_gap_adv_params adv_params;
  memset(&adv_params, 0, sizeof(adv_params));
  adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
  adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

  rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params, gap_event, NULL);
  if (rc != 0) {
    printf("[mouse] adv_start failed: %d\n", rc);
    return;
  }
  printf("[mouse] advertising as \"%s\"\n", DEVICE_NAME);
}

static void on_sync(void) {
  int rc = ble_hs_util_ensure_addr(0);
  if (rc != 0) {
    printf("[mouse] ensure_addr failed: %d\n", rc);
    return;
  }
  rc = ble_hs_id_infer_auto(0, &own_addr_type);
  if (rc != 0) {
    printf("[mouse] infer_auto failed: %d\n", rc);
    return;
  }

  uint8_t addr[6] = {0};
  ble_hs_id_copy_addr(own_addr_type, addr, NULL);
  printf("[mouse] host synced; addr type %d %02x:%02x:%02x:%02x:%02x:%02x\n",
         own_addr_type, addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);

  advertise();
}

static void on_reset(int reason) {
  printf("[mouse] host reset; reason=%d\n", reason);
}

int main(void) {
  printf("\n[mouse] BLE HID air mouse: hold BOOT and move the board\n");

  if (!libtocksync_ninedof_exists()) {
    printf("[mouse] no ninedof driver\n");
    return 1;
  }
  if (!libtock_button_exists()) {
    printf("[mouse] no button driver\n");
    return 1;
  }
  printf("[mouse] calibrating the gyroscope while the board rests\n");

  nimble_port_init();

  ble_hs_cfg.sync_cb         = on_sync;
  ble_hs_cfg.reset_cb        = on_reset;
  ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
  ble_hs_cfg.sm_io_cap       = BLE_SM_IO_CAP_NO_IO;
  ble_hs_cfg.sm_bonding      = 1;
  ble_hs_cfg.sm_sc = 1;
  ble_hs_cfg.sm_our_key_dist   = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

  ble_svc_gap_init();
  ble_svc_gatt_init();
  ble_store_config_init();

  int rc = ble_gatts_count_cfg(services);
  if (rc != 0) {
    printf("[mouse] gatts_count_cfg failed: %d\n", rc);
    return 1;
  }
  rc = ble_gatts_add_svcs(services);
  if (rc != 0) {
    printf("[mouse] gatts_add_svcs failed: %d\n", rc);
    return 1;
  }

  ble_svc_gap_device_name_set(DEVICE_NAME);
  ble_svc_gap_device_appearance_set(APPEARANCE_MOUSE);

  ble_npl_callout_init(&tick_callout, nimble_port_get_dflt_eventq(), tick, NULL);
  ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(TICK_MS));

  for ( ;;) {
    ble_npl_eventq_run(nimble_port_get_dflt_eventq());
  }
  return 0;
}
