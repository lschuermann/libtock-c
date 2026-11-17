// BLE HID "air mouse": moves the pointer of a paired host with the board's
// gyroscope while the BOOT (side) button is held, in every mode.
//
// The down button opens a menu to pick the mode, which sets what the left, up
// and right buttons do, to remove all bonds ("Unpair all", which asks to press
// right again to confirm), or to return the screen to the board's menu. In the
// menu, up and down move the selection, right picks it, and left closes the
// menu. The modes are:
//
// - Mouse: up is the left mouse button, left the right mouse button. While the
//   right button is held, tilting the board up raises the host's volume, and
//   tilting it down lowers it, by one step per VOLUME_STEP_DEG.
// - Presenter: left is the left arrow key, up and right are the right arrow
//   key, to go back and forth between slides.
//
// A button that is held as the menu closes does nothing until it is released.
//
// The device is always connectable and accepts any pairing request (Just
// Works, no I/O). It leaves starting the pairing to the host: a pairing that
// the device requests asks the host's user to confirm it, and the host drops
// the connection if they miss the dialog.
//
// A host that is still paired with the device after it lost its bonds (e.g.,
// as the kernel's flash was rewritten) reconnects whenever the device
// advertises, and disconnects as the device does not have its keys. After such
// a connection, the device pauses advertising for STALE_BOND_PAUSE_MS, and
// asks for the pairing to be removed on the host. It exposes a single
// HID-over-GATT service with a relative mouse report, a keyboard report, and a
// consumer control report (volume up and down). Every TICK_MS it reads the
// buttons, the gyroscope and the accelerometer. While the pointer button is
// pressed, it sends the rotation since the last tick as pointer motion.
// Changes of the mouse buttons are sent right away, as are changes of the
// keys.
//
// The screen shows the state of the link, the calibration, the buttons, and
// the rotation, below the menu's status bar. It is only drawn while this
// process is focused.
//
// While neither the pointer nor the volume is moved, the gyroscope's zero-rate offset is measured
// continuously from short windows of samples: whenever the board rests, and
// otherwise from the average of the quiet windows of the last few seconds. No motion is
// sent until the first such window, so moving the board at boot does not skew
// the offset. While the pointer or volume button is held, the offset is left
// alone, so the pointer and the volume only ever follow the board.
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
//
// Besides HID, the device has an orientation service: a client that
// subscribes to its characteristic gets the board's orientation as a unit
// quaternion, e.g. to show a live 3D model of the board. The orientation is
// the gyroscope's rotation, with the tilt corrected by the accelerometer. Its
// heading drifts (there is no compass), which is fine for showing how the
// board moves. Updates are sent every ORIENT_PERIOD_TICKS ticks while the board
// turns, and only while the controller has buffers to spare, so they never
// hold up mouse reports. Nothing is sent while nobody is subscribed.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <libtock-sync/sensors/ninedof.h>
#include <libtock/interface/button.h>

#include <u8g2-tock.h>
#include <u8g2.h>

#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

void ble_store_config_init(void);
// The bond store's CCCD table (ble_store_config_priv.h), read only for the
// debug output.
extern struct ble_store_value_cccd ble_store_config_cccds[];
extern int ble_store_config_num_cccds;

// Packets the controller can still accept, from NimBLE's host flow control.
// Not in a public header; read only for the debug output.
extern uint16_t ble_hs_hci_avail_pkts;
// ACL packets sent to the controller and reported done by it, counted by the
// NimBLE port (nimble/port/transport_tock.c).
extern uint32_t tock_hci_acl_sent;
extern uint32_t tock_hci_acl_completed;

#define DEVICE_NAME "Tock Air Mouse"
// Advertising pause after a host reconnected with a pairing the device lost.
#define STALE_BOND_PAUSE_MS 30000
#define APPEARANCE_MOUSE 0x03C2

// Buttons of the board, as numbered by the button driver. The side (BOOT)
// button enables the pointer, down opens the mode menu, and the mode sets what
// left, up and right do.
enum {
  BUTTON_LEFT,
  BUTTON_UP,
  BUTTON_DOWN,
  BUTTON_RIGHT,
  BUTTON_SIDE,
  BUTTON_COUNT,
};
#define BIT(button) (1u << (button))

// Modes: what the left, up and right buttons do.
enum {
  MODE_MOUSE,
  MODE_PRESENTER,
  MODE_COUNT,
};
static const char* const mode_names[MODE_COUNT] = {"Mouse", "Presenter"};
// Entries of the mode menu: the modes, removing all bonds, then leaving the
// app (only with a focus manager to return to).
#define MENU_UNPAIR MODE_COUNT
#define MENU_EXIT   (MODE_COUNT + 1)

// Mouse button bits of the mouse input report.
#define REPORT_LEFT  0x01
#define REPORT_RIGHT 0x02
// Bits of the pressed keys.
#define KEY_LEFT_ARROW  0x01
#define KEY_RIGHT_ARROW 0x02
// HID keyboard usages.
#define HID_KEY_RIGHT_ARROW 0x4F
#define HID_KEY_LEFT_ARROW  0x50
// Bits of the consumer control report.
#define CONSUMER_VOLUME_UP   0x01
#define CONSUMER_VOLUME_DOWN 0x02
// Report IDs of the report map.
#define REPORT_ID_MOUSE    1
#define REPORT_ID_KEYBOARD 2
#define REPORT_ID_CONSUMER 3

// Tilting the board up or down by this many degrees while the volume button
// is held raises or lowers the volume by one step. Each step is a press and a
// release of the volume key, on two ticks.
#define VOLUME_STEP_DEG 6.0f
// Tilt slower than this (degrees per second) is left out, as what remains of
// the gyroscope's offset error.
#define VOLUME_DEADZONE_DPS 1.0f
// Steps not yet sent are capped at this many, so a fast swing does not keep
// changing the volume long after the board stopped.
#define VOLUME_MAX_PENDING 8

// The kernel's focus manager control driver. Its upcall reports whether this
// process gained (1) or lost (2) the focus, i.e., the screen.
#define FOCUS_CONTROL_DRIVER_NUM 0xC0001
#define FOCUS_EVENT_FOCUSED      1
// Commands of the focus manager control driver: show the menu's status bar,
// and return the screen to the menu.
#define FOCUS_CONTROL_SET_BAR    3
#define FOCUS_CONTROL_UNFOCUS    7

// The screen is redrawn at most this often, in ms.
#define GUI_PERIOD_MS 100
// Rows at the top of the screen covered by the menu's status bar.
#define GUI_BAR_ROWS 8
// Rotation rate (mdps) at the edge of the rotation visualizer.
#define GUI_RATE_MDPS 100000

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

// Orientation service and its characteristic: notifies the orientation as 4
// little-endian int16, the unit quaternion w, x, y, z (board to world, world z
// up) times ORIENT_SCALE.
// 4f636a2e-5259-4de0-946f-c4931a5a6502
static const ble_uuid128_t orient_svc_uuid = BLE_UUID128_INIT(
  0x02, 0x65, 0x5a, 0x1a, 0x93, 0xc4, 0x6f, 0x94, 0xe0, 0x4d, 0x59, 0x52, 0x2e, 0x6a, 0x63, 0x4f);
// a58c778f-862a-47b9-80ec-2eb710ed4992
static const ble_uuid128_t orient_chr_uuid = BLE_UUID128_INIT(
  0x92, 0x49, 0xed, 0x10, 0xb7, 0x2e, 0xec, 0x80, 0xb9, 0x47, 0x2a, 0x86, 0x8f, 0x77, 0x8c, 0xa5);
#define ORIENT_SCALE 16384
// Send an update at most every this many ticks, and only once the orientation
// turned by more than ORIENT_MIN_DEG since the last one.
#define ORIENT_PERIOD_TICKS 2
#define ORIENT_MIN_DEG      0.3f
// Only send while the controller has more than this many free packet buffers,
// leaving them for mouse reports.
#define ORIENT_MIN_FREE_PKTS 1
// The accelerometer turns the orientation's tilt towards it at ORIENT_KP
// (1/s), while it measures within ORIENT_TRUST_MG of 1 g. Looser than the
// pointer's TILT_* limits: the shown tilt should settle while the board is
// being moved around, and a slight error does not matter.
#define ORIENT_KP       1.0f
#define ORIENT_TRUST_MG 150

// Report map: a mouse with three buttons (left, right, and middle, which is
// always released) and relative 8-bit X and Y, a keyboard with modifier keys
// (always released) and up to 6 pressed keys, and a consumer control with the
// volume up and down keys.
static const uint8_t report_map[] = {
  0x05, 0x01, // Usage Page (Generic Desktop)
  0x09, 0x02, // Usage (Mouse)
  0xA1, 0x01, // Collection (Application)
  0x85, REPORT_ID_MOUSE, // Report ID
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

  0x05, 0x01, // Usage Page (Generic Desktop)
  0x09, 0x06, // Usage (Keyboard)
  0xA1, 0x01, // Collection (Application)
  0x85, REPORT_ID_KEYBOARD, // Report ID
  0x05, 0x07, //   Usage Page (Keyboard/Keypad)
  0x19, 0xE0, //   Usage Minimum (Left Control)
  0x29, 0xE7, //   Usage Maximum (Right GUI)
  0x15, 0x00, //   Logical Minimum (0)
  0x25, 0x01, //   Logical Maximum (1)
  0x75, 0x01, //   Report Size (1)
  0x95, 0x08, //   Report Count (8)
  0x81, 0x02, //   Input (Data, Variable, Absolute): modifiers
  0x75, 0x08, //   Report Size (8)
  0x95, 0x01, //   Report Count (1)
  0x81, 0x03, //   Input (Constant): reserved
  0x75, 0x08, //   Report Size (8)
  0x95, 0x06, //   Report Count (6)
  0x15, 0x00, //   Logical Minimum (0)
  0x25, 0x65, //   Logical Maximum (101)
  0x19, 0x00, //   Usage Minimum (0)
  0x29, 0x65, //   Usage Maximum (101)
  0x81, 0x00, //   Input (Data, Array): keys
  0xC0,       // End Collection

  0x05, 0x0C, // Usage Page (Consumer)
  0x09, 0x01, // Usage (Consumer Control)
  0xA1, 0x01, // Collection (Application)
  0x85, REPORT_ID_CONSUMER, // Report ID
  0x15, 0x00, //   Logical Minimum (0)
  0x25, 0x01, //   Logical Maximum (1)
  0x09, 0xE9, //   Usage (Volume Increment)
  0x09, 0xEA, //   Usage (Volume Decrement)
  0x75, 0x01, //   Report Size (1)
  0x95, 0x02, //   Report Count (2)
  0x81, 0x02, //   Input (Data, Variable, Absolute)
  0x75, 0x06, //   Report Size (6)
  0x95, 0x01, //   Report Count (1)
  0x81, 0x03, //   Input (Constant): padding
  0xC0,       // End Collection
};

// bcdHID 1.11, country code 0, flags: normally connectable.
static const uint8_t hid_info[] = {0x11, 0x01, 0x00, 0x02};
// Report ID and report type 1 (input) of the mouse, keyboard and consumer
// control reports.
static const uint8_t report_reference[]          = {REPORT_ID_MOUSE, 0x01};
static const uint8_t keyboard_report_reference[] = {REPORT_ID_KEYBOARD, 0x01};
static const uint8_t consumer_report_reference[] = {REPORT_ID_CONSUMER, 0x01};

static uint8_t own_addr_type;
static uint16_t input_report_handle;
static uint16_t keyboard_report_handle;
static uint16_t conn_handle = BLE_HS_CONN_HANDLE_NONE;
static bool notify_enabled;
// The bond store's read function, which `store_read_check` wraps.
static ble_store_read_fn* store_read;
// The host of the current connection is paired with keys the device lost.
static bool stale_bond;
// Advertising is paused after such a connection.
static bool adv_paused;
static struct ble_npl_callout adv_callout;
static bool keyboard_notify_enabled;
static uint16_t consumer_report_handle;
static bool consumer_notify_enabled;
static uint16_t orient_handle;
static bool orient_notify_enabled;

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
// The board's orientation, a unit quaternion w, x, y, z turning board
// coordinates into world coordinates (z up, heading arbitrary). Zero until the
// first accelerometer sample.
static float orient[4];
// The orientation in the last update sent, and ticks since then. Sent at once
// after a client subscribes.
static float orient_sent[4];
static int orient_ticks;
static bool orient_force;
// Fractions of a pointer count not yet sent.
static float acc_x, acc_y;
static bool was_pressed;
// Whether the pointer or the volume followed the board on the last tick.
static bool was_moving;
// Mouse buttons in the last report sent.
static uint8_t sent_buttons;
// Keys (KEY_*) in the last keyboard report sent.
static uint8_t sent_keys;
// Consumer keys (CONSUMER_*) in the last consumer control report sent.
static uint8_t sent_consumer;
// Tilt (degrees, up positive) towards the next volume step, and the steps
// (up positive) not yet sent.
static float volume_angle;
static int volume_pending;

// The current mode (MODE_*), and the mode menu: whether it is open, and its
// selected entry.
static int mode = MODE_MOUSE;
static bool menu_open;
static int menu_sel;
// "Unpair all" was picked once and asks for confirmation.
static bool menu_confirm;
// Buttons (BIT(BUTTON_*)) pressed on the last tick, to act on new presses, and
// those that do nothing until released, as they were held as the menu closed.
static uint32_t held_buttons;
static uint32_t ignored_buttons;
static struct ble_npl_callout tick_callout;

// The screen, if there is one.
static u8g2_t u8g2;
static bool gui_available;
// Whether this process is focused, i.e., shown on the screen.
static bool focused = true;
// Redraw at once, e.g., after gaining the focus or a button change.
static bool gui_dirty = true;
static uint32_t gui_drawn_at;
// What the screen shows: the mouse buttons, the keys, and the yaw and pitch
// rates (mdps) of the last tick.
static uint8_t gui_buttons;
static uint8_t gui_keys;
static bool gui_volume;
static int gui_yaw, gui_pitch;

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

static const uint8_t idle_report[3]          = {0};
static const uint8_t idle_keyboard_report[8] = {0};

static const struct hid_attr attr_info   = {"HID information", hid_info, sizeof(hid_info)};
static const struct hid_attr attr_map    = {"report map", report_map, sizeof(report_map)};
static const struct hid_attr attr_ctrl   = {"HID control point", NULL, 0};
static const struct hid_attr attr_report = {"input report", idle_report, sizeof(idle_report)};
static const struct hid_attr attr_ref    = {"report reference", report_reference,
  sizeof(report_reference)};
static const struct hid_attr attr_keyboard_report = {"keyboard input report", idle_keyboard_report,
  sizeof(idle_keyboard_report)};
static const struct hid_attr attr_keyboard_ref = {"keyboard report reference",
  keyboard_report_reference, sizeof(keyboard_report_reference)};
static const uint8_t idle_consumer_report[1] = {0};
static const struct hid_attr attr_consumer_report = {"consumer input report", idle_consumer_report,
  sizeof(idle_consumer_report)};
static const struct hid_attr attr_consumer_ref = {"consumer report reference",
  consumer_report_reference, sizeof(consumer_report_reference)};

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

// The orientation, scaled to int16 little-endian w, x, y, z.
static void orient_pack(uint8_t out[8]) {
  for (int i = 0; i < 4; i++) {
    int16_t v = (int16_t)lrintf(orient[i] * ORIENT_SCALE);
    out[2 * i]     = (uint8_t)(v & 0xFF);
    out[2 * i + 1] = (uint8_t)((uint16_t)v >> 8);
  }
}

static int orient_access(uint16_t conn __attribute__((unused)),
                         uint16_t attr_handle __attribute__((unused)),
                         struct ble_gatt_access_ctxt* ctxt, void* arg __attribute__((unused))) {
  if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_UNLIKELY;
  uint8_t value[8];
  orient_pack(value);
  return os_mbuf_append(ctxt->om, value, sizeof(value)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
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
      {
        .uuid        = BLE_UUID16_DECLARE(0x2A4D), // Report
        .access_cb   = hid_access,
        .arg         = (void*)&attr_keyboard_report,
        .val_handle  = &keyboard_report_handle,
        .flags       = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
        .descriptors = (struct ble_gatt_dsc_def[]) {
          {
            .uuid      = BLE_UUID16_DECLARE(0x2908), // Report Reference
            .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
            .access_cb = hid_access,
            .arg       = (void*)&attr_keyboard_ref,
          },
          { 0 },
        },
      },
      {
        .uuid        = BLE_UUID16_DECLARE(0x2A4D), // Report
        .access_cb   = hid_access,
        .arg         = (void*)&attr_consumer_report,
        .val_handle  = &consumer_report_handle,
        .flags       = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_NOTIFY,
        .descriptors = (struct ble_gatt_dsc_def[]) {
          {
            .uuid      = BLE_UUID16_DECLARE(0x2908), // Report Reference
            .att_flags = BLE_ATT_F_READ | BLE_ATT_F_READ_ENC,
            .access_cb = hid_access,
            .arg       = (void*)&attr_consumer_ref,
          },
          { 0 },
        },
      },
      { 0 },
    },
  },
  {
    // Orientation. Readable without encryption: it is not sensitive, and a
    // client then needs no pairing of its own.
    .type = BLE_GATT_SVC_TYPE_PRIMARY,
    .uuid = &orient_svc_uuid.u,
    .characteristics = (struct ble_gatt_chr_def[]) {
      {
        .uuid       = &orient_chr_uuid.u,
        .access_cb  = orient_access,
        .val_handle = &orient_handle,
        .flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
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

// Sets the orientation to one with the board's tilt as measured by `up`, the
// (unit) accelerometer reading: the rotation turning `up` onto the world's z.
static void orient_from_tilt(const float up[3]) {
  if (up[2] < -0.999f) {
    // Upside down: half a turn around x
    orient[0] = 0, orient[1] = 1, orient[2] = 0, orient[3] = 0;
    return;
  }
  // Half-way quaternion: (1 + up . z, up x z), normalized
  float q[4] = {1 + up[2], up[1], -up[0], 0};
  float len  = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
  for (int i = 0; i < 4; i++) orient[i] = q[i] / len;
}

// Turns the orientation by the offset-corrected rotation rate `g` (mdps) over
// `dt` seconds, and its tilt towards the accelerometer reading `a` (mg). Until
// the gyroscope offset is known, it just follows the accelerometer's tilt.
static void orient_update(const int g[3], const int a[3], float dt) {
  float up[3] = {a[0], a[1], a[2]};
  float a_len = sqrtf(dot(up, up));
  if (!normalize(up)) return;
  float* q = orient;
  if (!calibrated || q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3] < 0.5f) {
    orient_from_tilt(up);
    return;
  }

  // Rotation rate in rad/s, in board coordinates
  float w[3] = {g[0] * MDEG_TO_RAD, g[1] * MDEG_TO_RAD, g[2] * MDEG_TO_RAD};
  if (fabsf(a_len - 1000) < ORIENT_TRUST_MG) {
    // The world's up in board coordinates, as estimated (the third row of the
    // rotation matrix), and the rotation that turns it towards the measured
    // one (cf. track_gravity)
    float est[3] = {2 * (q[1] * q[3] - q[0] * q[2]), 2 * (q[2] * q[3] + q[0] * q[1]),
                    1 - 2 * (q[1] * q[1] + q[2] * q[2])};
    float err[3];
    cross(up, est, err);
    for (int i = 0; i < 3; i++) w[i] += ORIENT_KP * err[i];
  }

  // q' = q + dt / 2 * q (0, w)
  float h  = dt / 2;
  float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
  q[0] += h * (-q1 * w[0] - q2 * w[1] - q3 * w[2]);
  q[1] += h * (q0 * w[0] + q2 * w[2] - q3 * w[1]);
  q[2] += h * (q0 * w[1] + q3 * w[0] - q1 * w[2]);
  q[3] += h * (q0 * w[2] + q1 * w[1] - q2 * w[0]);
  float len = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  for (int i = 0; i < 4; i++) q[i] /= len;
}

// Notifies the subscribed client of the orientation, if it turned noticeably
// since the last update, and there are buffers to spare.
static void orient_send(void) {
  if (!orient_notify_enabled || conn_handle == BLE_HS_CONN_HANDLE_NONE) return;
  // Not known before the first accelerometer sample
  if (orient[0] * orient[0] + orient[1] * orient[1] + orient[2] * orient[2] + orient[3] * orient[3] < 0.5f) return;
  if (++orient_ticks < ORIENT_PERIOD_TICKS && !orient_force) return;
  // Two unit quaternions are an angle t apart when |q1 . q2| = cos(t / 2)
  float d = fabsf(orient[0] * orient_sent[0] + orient[1] * orient_sent[1] + orient[2] * orient_sent[2] +
                  orient[3] * orient_sent[3]);
  if (!orient_force && d > cosf(ORIENT_MIN_DEG / 2 * 1000 * MDEG_TO_RAD)) return;
  if (ble_hs_hci_avail_pkts <= ORIENT_MIN_FREE_PKTS) return;

  uint8_t value[8];
  orient_pack(value);
  struct os_mbuf* om = ble_hs_mbuf_from_flat(value, sizeof(value));
  // On failure, the next tick tries again.
  if (om && ble_gatts_notify_custom(conn_handle, orient_handle, om) == 0) {
    memcpy(orient_sent, orient, sizeof(orient_sent));
    orient_ticks = 0;
    orient_force = false;
  }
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

// Sends a report of the mouse buttons and the motion, if the host subscribed
// and there is anything new to report.
static void send_report(uint8_t buttons, int dx, int dy) {
  if (!notify_enabled || (dx == 0 && dy == 0 && buttons == sent_buttons)) return;

  uint8_t report[3]  = {buttons, (uint8_t)(int8_t)dx, (uint8_t)(int8_t)dy};
  uint32_t t0        = ble_npl_time_get();
  struct os_mbuf* om = ble_hs_mbuf_from_flat(report, sizeof(report));
  // Out of buffers or a full queue only drops this tick's motion; a button
  // change is sent again on the next tick.
  if (om && ble_gatts_notify_custom(conn_handle, input_report_handle, om) == 0) {
    sent_buttons = buttons;
    stat_reports++;
    stat_dx += dx;
    stat_dy += dy;
  } else {
    stat_failed++;
  }
  uint32_t ms = took("notify", t0);
  if (ms > stat_max_notify) stat_max_notify = ms;
}

// Sends a keyboard report of the pressed keys (KEY_*), if the host subscribed
// and they changed.
static void send_keys(uint8_t keys) {
  if (!keyboard_notify_enabled || keys == sent_keys) return;

  // Modifiers, reserved, and up to 6 keys.
  uint8_t report[8] = {0};
  int n = 2;
  if (keys & KEY_LEFT_ARROW) report[n++] = HID_KEY_LEFT_ARROW;
  if (keys & KEY_RIGHT_ARROW) report[n++] = HID_KEY_RIGHT_ARROW;

  struct os_mbuf* om = ble_hs_mbuf_from_flat(report, sizeof(report));
  // On failure, the keys are sent again on the next tick.
  if (om && ble_gatts_notify_custom(conn_handle, keyboard_report_handle, om) == 0) {
    sent_keys = keys;
  }
}

// Sends a consumer control report of the volume keys, if the host
// subscribed. Each pending volume step is a press on one tick and a release on
// the next, so the host sees a single step and never repeats the key.
static void send_consumer(void) {
  if (!consumer_notify_enabled) return;
  uint8_t report = 0;
  if (sent_consumer == 0 && volume_pending != 0) {
    report = volume_pending > 0 ? CONSUMER_VOLUME_UP : CONSUMER_VOLUME_DOWN;
  }
  if (report == sent_consumer) return;

  struct os_mbuf* om = ble_hs_mbuf_from_flat(&report, sizeof(report));
  // On failure, the report is sent again on the next tick.
  if (om && ble_gatts_notify_custom(conn_handle, consumer_report_handle, om) == 0) {
    sent_consumer = report;
    if (report & CONSUMER_VOLUME_UP) volume_pending--;
    if (report & CONSUMER_VOLUME_DOWN) volume_pending++;
  }
}

// Adds the pitch rate (mdps, positive tilting the board down) over `dt`
// seconds to the tilt towards the next volume step, and turns whole steps of
// VOLUME_STEP_DEG into pending volume steps.
static void add_volume(float pitch, float dt) {
  float dps = pitch / 1000;
  if (fabsf(dps) <= VOLUME_DEADZONE_DPS) return;
  volume_angle -= dps * dt;
  while (volume_angle >= VOLUME_STEP_DEG) {
    volume_angle -= VOLUME_STEP_DEG;
    if (volume_pending < VOLUME_MAX_PENDING) volume_pending++;
  }
  while (volume_angle <= -VOLUME_STEP_DEG) {
    volume_angle += VOLUME_STEP_DEG;
    if (volume_pending > -VOLUME_MAX_PENDING) volume_pending--;
  }
}

// Whether there is a focus manager, i.e., a menu to return the screen to.
static bool focus_manager;

static int menu_entries(void) {
  return MENU_UNPAIR + 1 + (focus_manager ? 1 : 0);
}

// Removes all bonds: disconnects bonded hosts, and clears the bond store
// (keys and subscriptions), in RAM and in flash. Hosts keep their side of the
// pairing until it is removed there.
static void unpair_all(void) {
  ble_addr_t peers[MYNEWT_VAL(BLE_STORE_MAX_BONDS)];
  int n  = 0;
  int rc = ble_store_util_bonded_peers(peers, &n, MYNEWT_VAL(BLE_STORE_MAX_BONDS));
  if (rc != 0) n = 0;
  for (int i = 0; i < n; i++) {
    // Also terminates a connection to the peer and drops it from the
    // controller's resolving list.
    rc = ble_gap_unpair(&peers[i]);
    if (rc != 0) printf("[mouse] unpair failed: %d\n", rc);
  }
  // Anything left over, e.g. subscriptions of hosts without a bond.
  rc = ble_store_clear();
  if (rc != 0) printf("[mouse] clearing the bond store failed: %d\n", rc);
  printf("[mouse] removed %d bond(s); remove the pairing on the hosts too\n", n);
}

static void menu_close(void) {
  menu_open    = false;
  menu_confirm = false;
  gui_dirty = true;
  // The button that closed the menu must not act in the mode.
  ignored_buttons = held_buttons & ~BIT(BUTTON_SIDE);
}

// Acts on the buttons newly pressed (BIT(BUTTON_*)) while the mode menu is
// open.
static void menu_press(uint32_t presses) {
  // Called on every tick; only new presses act.
  if (presses == 0) return;
  int n = menu_entries();
  gui_dirty = true;
  if (menu_confirm) {
    // Right confirms; any other button cancels and stays in the menu.
    menu_confirm = false;
    if (presses & BIT(BUTTON_RIGHT)) {
      menu_close();
      unpair_all();
    }
    return;
  }
  if (presses & BIT(BUTTON_UP)) menu_sel = (menu_sel + n - 1) % n;
  if (presses & BIT(BUTTON_DOWN)) menu_sel = (menu_sel + 1) % n;
  if (presses & BIT(BUTTON_LEFT)) {
    menu_close();
  } else if (presses & BIT(BUTTON_RIGHT)) {
    if (menu_sel == MENU_UNPAIR) {
      menu_confirm = true;
      return;
    }
    menu_close();
    if (menu_sel == MENU_EXIT) {
      syscall_return_t ret = command(FOCUS_CONTROL_DRIVER_NUM, FOCUS_CONTROL_UNFOCUS, 0, 0);
      if (ret.type != TOCK_SYSCALL_SUCCESS) printf("[mouse] could not return to the menu\n");
    } else if (menu_sel != mode) {
      mode = menu_sel;
      printf("[mouse] mode: %s\n", mode_names[mode]);
    }
  }
}

// Upcall of the focus manager: this process gained or lost the screen.
static void focus_upcall(int event, __attribute__((unused)) int unused1,
                         __attribute__((unused)) int unused2, __attribute__((unused)) void* opaque) {
  focused = event == FOCUS_EVENT_FOCUSED;
  // The mode menu is closed when the board's menu takes the screen.
  if (!focused) menu_open = false;
  gui_dirty = true;
}

static void gui_init(void) {
  // With a focus manager, the screen is only shown once the menu focuses
  // this process. The GUI leaves room for the menu's status bar.
  focus_manager = driver_exists(FOCUS_CONTROL_DRIVER_NUM);
  if (focus_manager) {
    focused = false;
    subscribe(FOCUS_CONTROL_DRIVER_NUM, 0, focus_upcall, NULL);
  }
  gui_available = u8g2_tock_init(&u8g2) == 0;
  if (!gui_available) {
    printf("[mouse] no screen\n");
    return;
  }
  if (focus_manager) command(FOCUS_CONTROL_DRIVER_NUM, FOCUS_CONTROL_SET_BAR, 1, 0);
}

// Draws a mouse button or key: `label` in a box, filled while pressed.
static void gui_draw_button(int x, int y, const char* label, bool pressed) {
  const int w = 16, h = 16;
  if (pressed) {
    u8g2_DrawBox(&u8g2, x, y, w, h);
    u8g2_SetDrawColor(&u8g2, 0);
  } else {
    u8g2_DrawFrame(&u8g2, x, y, w, h);
  }
  u8g2_DrawStr(&u8g2, x + (w - u8g2_GetStrWidth(&u8g2, label)) / 2, y + h - 4, label);
  u8g2_SetDrawColor(&u8g2, 1);
}

// Draws the rotation rate as a dot that moves the way the pointer would, in a
// square at (x, y) of `size` pixels.
static void gui_draw_rotation(int x, int y, int size) {
  int r  = size / 2;
  int cx = x + r, cy = y + r;
  u8g2_DrawFrame(&u8g2, x, y, size, size);
  for (int i = 2; i < size - 2; i += 3) {
    u8g2_DrawPixel(&u8g2, x + i, cy);
    u8g2_DrawPixel(&u8g2, cx, y + i);
  }

  if (!calibrated) {
    u8g2_DrawStr(&u8g2, cx - u8g2_GetStrWidth(&u8g2, "?") / 2, cy + 4, "?");
    return;
  }

  // Positive yaw moves the pointer left, positive pitch down.
  int px = cx - (int)((long)gui_yaw * (r - 3) / GUI_RATE_MDPS);
  int py = cy + (int)((long)gui_pitch * (r - 3) / GUI_RATE_MDPS);
  if (px < x + 3) px = x + 3;
  if (px > x + size - 4) px = x + size - 4;
  if (py < y + 3) py = y + 3;
  if (py > y + size - 4) py = y + size - 4;
  u8g2_DrawLine(&u8g2, cx, cy, px, py);
  if (was_pressed) {
    u8g2_DrawDisc(&u8g2, px, py, 2, U8G2_DRAW_ALL);
  } else {
    u8g2_DrawCircle(&u8g2, px, py, 2, U8G2_DRAW_ALL);
  }
}

// Draws the mode menu: the modes, the current one marked, removing the bonds,
// and leaving the app, with the selected entry inverted.
static void gui_draw_menu(int top) {
  // Four 10-row entries fit below the status bar and the header.
  const int row = 10;
  int width     = u8g2_GetDisplayWidth(&u8g2);
  char line[20];

  if (menu_confirm) {
    // Full-screen prompt: right removes the bonds, any other button cancels.
    u8g2_DrawStr(&u8g2, 0, top + 9, "Unpair all hosts?");
    u8g2_DrawHLine(&u8g2, 0, top + 11, width);
    u8g2_DrawStr(&u8g2, 0, top + 24, "Removes every bond.");
    u8g2_DrawStr(&u8g2, 0, top + 34, "Remove the device on");
    u8g2_DrawStr(&u8g2, 0, top + 44, "the hosts too.");
    u8g2_DrawStr(&u8g2, 0, top + 55, "<no");
    u8g2_DrawStr(&u8g2, width - u8g2_GetStrWidth(&u8g2, ">yes"), top + 55, ">yes");
    return;
  }

  u8g2_DrawStr(&u8g2, 0, top + 9, "Mode");
  u8g2_DrawStr(&u8g2, width - u8g2_GetStrWidth(&u8g2, "<back >ok"), top + 9, "<back >ok");
  u8g2_DrawHLine(&u8g2, 0, top + 11, width);
  for (int i = 0; i < menu_entries(); i++) {
    int y = top + 13 + i * row;
    if (i == MENU_EXIT) {
      snprintf(line, sizeof(line), "  Exit to menu");
    } else if (i == MENU_UNPAIR) {
      snprintf(line, sizeof(line), "  Unpair all");
    } else {
      snprintf(line, sizeof(line), "%c %s", i == mode ? '*' : ' ', mode_names[i]);
    }
    if (i == menu_sel) {
      u8g2_DrawBox(&u8g2, 0, y, width, row);
      u8g2_SetDrawColor(&u8g2, 0);
    }
    u8g2_DrawStr(&u8g2, 2, y + row - 2, line);
    u8g2_SetDrawColor(&u8g2, 1);
  }
}

// Draws `label` inverted in a bar at `y`, or `idle` plainly.
static void gui_draw_status(int y, const char* label, bool active, const char* idle) {
  if (active) {
    u8g2_DrawBox(&u8g2, 0, y, 70, 12);
    u8g2_SetDrawColor(&u8g2, 0);
    u8g2_DrawStr(&u8g2, 2, y + 9, label);
    u8g2_SetDrawColor(&u8g2, 1);
  } else {
    u8g2_DrawStr(&u8g2, 2, y + 9, idle);
  }
}

static void gui_draw(void) {
  char line[16];
  u8g2_ClearBuffer(&u8g2);
  u8g2_SetFont(&u8g2, u8g2_font_6x10_tr);

  // The menu's status bar covers the top GUI_BAR_ROWS rows.
  int top = GUI_BAR_ROWS;
  if (menu_open) {
    gui_draw_menu(top);
    u8g2_SendBuffer(&u8g2);
    return;
  }

  const char* link = adv_paused ? "stale"
                     : conn_handle == BLE_HS_CONN_HANDLE_NONE ? "adv"
                     : notify_enabled ? "ready" : "conn";
  snprintf(line, sizeof(line), "BLE: %s", link);
  u8g2_DrawStr(&u8g2, 0, top + 10, line);
  // Until the gyroscope is calibrated, the rotation shows a question mark.
  u8g2_DrawStr(&u8g2, 0, top + 21, mode_names[mode]);

  if (was_pressed) {
    gui_draw_status(top + 24, "POINTER ON", true, NULL);
  } else {
    gui_draw_status(top + 24, "VOLUME", gui_volume, "down: menu");
  }

  if (mode == MODE_MOUSE) {
    gui_draw_button(0, top + 39, "L", gui_buttons & REPORT_LEFT);
    gui_draw_button(18, top + 39, "R", gui_buttons & REPORT_RIGHT);
    gui_draw_button(36, top + 39, "V", gui_volume);
  } else {
    gui_draw_button(0, top + 39, "<", gui_keys & KEY_LEFT_ARROW);
    gui_draw_button(18, top + 39, ">", gui_keys & KEY_RIGHT_ARROW);
  }

  int size = u8g2_GetDisplayHeight(&u8g2) - top - 2;
  gui_draw_rotation(u8g2_GetDisplayWidth(&u8g2) - size, top + 2, size);

  u8g2_SendBuffer(&u8g2);
}

// Redraws the screen if it is shown, and changed or GUI_PERIOD_MS passed.
static void gui_update(void) {
  if (!gui_available || !focused) return;
  uint32_t now = ble_npl_time_get();
  if (!gui_dirty && now - gui_drawn_at < GUI_PERIOD_MS) return;
  gui_dirty    = false;
  gui_drawn_at = now;
  gui_draw();
}

static void tick(struct ble_npl_event* ev __attribute__((unused))) {
  ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(TICK_MS));
  link_check();
  gui_update();

  uint32_t now   = ble_npl_time_get();
  uint32_t dt_ms = last_tick == 0 ? TICK_MS : now - last_tick;
  if (dt_ms > TICK_MS + SLOW_MS) {
    printf("[mouse] slow: %lu ms since the last tick\n", (unsigned long)dt_ms);
  }
  last_tick = now;
  if (dt_ms > MAX_DT_MS) dt_ms = MAX_DT_MS;
  float dt = dt_ms / 1000.0f;

  // Without the focus, all buttons read as released.
  uint32_t held = 0;
  for (int i = 0; i < BUTTON_COUNT; i++) {
    int value = 0;
    libtock_button_read(i, &value);
    if (value) held |= BIT(i);
  }
  uint32_t presses = held & ~held_buttons;
  held_buttons     = held;
  ignored_buttons &= held;

  if (menu_open) {
    menu_press(presses);
  } else if (presses & BIT(BUTTON_DOWN)) {
    menu_open = true;
    menu_sel  = mode;
    gui_dirty = true;
  }

  // The mode's buttons, released while the menu is open.
  int pressed     = (held & BIT(BUTTON_SIDE)) != 0;
  uint32_t active = menu_open ? 0 : held & ~ignored_buttons;
  uint8_t buttons = 0, keys = 0;
  bool volume     = false;
  if (mode == MODE_MOUSE) {
    if (active & BIT(BUTTON_UP)) buttons |= REPORT_LEFT;
    if (active & BIT(BUTTON_LEFT)) buttons |= REPORT_RIGHT;
    volume = (active & BIT(BUTTON_RIGHT)) != 0;
  } else {
    if (active & BIT(BUTTON_LEFT)) keys |= KEY_LEFT_ARROW;
    if (active & (BIT(BUTTON_UP) | BIT(BUTTON_RIGHT))) keys |= KEY_RIGHT_ARROW;
  }
  if (buttons != gui_buttons || keys != gui_keys || volume != gui_volume) {
    if (volume != gui_volume) volume_angle = 0;
    gui_buttons = buttons;
    gui_keys    = keys;
    gui_volume  = volume;
    gui_dirty   = true;
  }
  send_keys(keys);
  send_consumer();

  // While the board moves the pointer or the volume, the offset is left alone.
  bool moving = pressed || volume;
  if (moving != was_moving) {
    was_moving = moving;
    rest_reset();
  }
  if (pressed != was_pressed) {
    was_pressed = pressed;
    gui_dirty   = true;
    acc_x       = acc_y = 0;
    printf("[mouse] pointer button %s%s%s\n", pressed ? "pressed" : "released",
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
    send_report(buttons, 0, 0);
    return;
  }
  // The driver reports a failed I2C transfer as an all-zero reading. The
  // accelerometer always measures gravity, so it is never all zero.
  if ((g[0] == 0 && g[1] == 0 && g[2] == 0) || (a[0] == 0 && a[1] == 0 && a[2] == 0)) {
    stat_errors++;
    send_report(buttons, 0, 0);
    return;
  }
  if (g[0] == last_raw[0] && g[1] == last_raw[1] && g[2] == last_raw[2]) stat_repeats++;
  if (!moving) rest_update(g, a);
  for (int i = 0; i < 3; i++) {
    last_raw[i] = g[i];
    g[i]       -= (int)gyro_bias[i];
  }
  track_gravity(g, a, dt, moving);
  orient_update(g, a, dt);
  orient_send();

  // The rotation is shown on the screen whenever the offset is known. It
  // moves the pointer while the pointer button is pressed, and the volume
  // while the volume button is.
  float across[3], turn[3];
  bool axes   = calibrated && pointer_axes(across, turn);
  float yaw   = 0, pitch = 0;
  if (axes) {
    float w[3] = {g[0], g[1], g[2]};
    yaw   = dot(w, turn);
    pitch = dot(w, across);
  }
  gui_yaw   = (int)yaw;
  gui_pitch = (int)pitch;

  if (volume && axes) add_volume(pitch, dt);

  int dx = 0, dy = 0;
  if (pressed && axes) {
    add_rotation(yaw, pitch, dt);
    take_counts(&dx, &dy);
  }
  send_report(buttons, dx, dy);

  if (!pressed || !calibrated) {
    stat_repeats = 0;
    return;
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

// Wraps the bond store's reads. NimBLE reads the device's keys for a peer
// only when the peer restores encryption with them, so a miss means that it
// is paired with keys the device lost.
static int store_read_check(int obj_type, const union ble_store_key* key,
                            union ble_store_value* value) {
  int rc = store_read(obj_type, key, value);
  if (obj_type == BLE_STORE_OBJ_TYPE_OUR_SEC && rc == BLE_HS_ENOENT && !stale_bond) {
    stale_bond = true;
    gui_dirty  = true;
    uint8_t own[6] = {0};
    ble_hs_id_copy_addr(own_addr_type, own, NULL);
    const uint8_t* peer = key->sec.peer_addr.val;
    printf("[mouse] host %02x:%02x:%02x:%02x:%02x:%02x is paired with keys this device lost; "
           "remove the pairing on the host (e.g., `bluetoothctl remove "
           "%02X:%02X:%02X:%02X:%02X:%02X`) and pair again\n",
           peer[5], peer[4], peer[3], peer[2], peer[1], peer[0],
           own[5], own[4], own[3], own[2], own[1], own[0]);
  }
  return rc;
}

static void adv_resume(struct ble_npl_event* ev __attribute__((unused))) {
  adv_paused = false;
  gui_dirty  = true;
  advertise();
}

// Debug: prints the stored subscriptions (CCCDs) of bonded hosts.
static void dump_cccds(void) {
  printf("[mouse] %d/%d stored subscriptions\n", ble_store_config_num_cccds,
         MYNEWT_VAL(BLE_STORE_MAX_CCCDS));
  for (int i = 0; i < ble_store_config_num_cccds; i++) {
    const struct ble_store_value_cccd* c = &ble_store_config_cccds[i];
    const uint8_t* a = c->peer_addr.val;
    printf("[mouse]   %02x:%02x:%02x:%02x:%02x:%02x handle %u flags %u\n", a[5], a[4], a[3],
           a[2], a[1], a[0], c->chr_val_handle, c->flags);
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
      // The host pairs, or re-encrypts if it is bonded, on its own: as the
      // user pairs the device, or when it reads the encrypted HID attributes.
      // Ask for a short connection interval for smooth motion. The host
      // decides.
      struct ble_gap_upd_params params = {
        .itvl_min = 6,             // 7.5 ms
        .itvl_max = 12,            // 15 ms
        .latency  = 0,
        .supervision_timeout = 400, // 4 s
      };
      int rc = ble_gap_update_params(conn_handle, &params);
      if (rc != 0) printf("[mouse] update_params failed: %d\n", rc);
      break;
    }

    case BLE_GAP_EVENT_DISCONNECT:
      printf("[mouse] disconnected; reason=0x%x\n", event->disconnect.reason);
      conn_handle    = BLE_HS_CONN_HANDLE_NONE;
      notify_enabled = false;
      keyboard_notify_enabled = false;
      orient_notify_enabled   = false;
      sent_buttons   = 0;
      sent_keys      = 0;
      consumer_notify_enabled = false;
      sent_consumer  = 0;
      volume_pending = 0;
      if (stale_bond) {
        // The host would reconnect at once, and fail again.
        stale_bond = false;
        adv_paused = true;
        gui_dirty  = true;
        printf("[mouse] not advertising for %d s\n", STALE_BOND_PAUSE_MS / 1000);
        ble_npl_callout_reset(&adv_callout, ble_npl_time_ms_to_ticks32(STALE_BOND_PAUSE_MS));
      } else {
        advertise();
      }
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
        // The connection stays up, so the host can pair again.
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
      } else if (event->subscribe.attr_handle == keyboard_report_handle) {
        keyboard_notify_enabled = event->subscribe.cur_notify;
        printf("[mouse] host %s keyboard input reports\n",
               keyboard_notify_enabled ? "subscribed to" : "unsubscribed from");
      } else if (event->subscribe.attr_handle == consumer_report_handle) {
        consumer_notify_enabled = event->subscribe.cur_notify;
        printf("[mouse] host %s consumer control reports\n",
               consumer_notify_enabled ? "subscribed to" : "unsubscribed from");
      } else if (event->subscribe.attr_handle == orient_handle) {
        orient_notify_enabled = event->subscribe.cur_notify;
        orient_force          = orient_notify_enabled;
        printf("[mouse] client %s the orientation\n",
               orient_notify_enabled ? "subscribed to" : "unsubscribed from");
      }
      // Logged before NimBLE updates the stored subscriptions.
      dump_cccds();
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
  printf("\n[mouse] BLE HID air mouse: hold BOOT and move the board; down opens the mode menu. "
         "Mouse mode: up and left are the left and right mouse buttons, hold right and tilt "
         "for volume. Presenter mode: left and up/right are the arrow keys\n");

  if (!libtocksync_ninedof_exists()) {
    printf("[mouse] no ninedof driver\n");
    return 1;
  }
  if (!libtock_button_exists()) {
    printf("[mouse] no button driver\n");
    return 1;
  }
  printf("[mouse] calibrating the gyroscope while the board rests\n");
  gui_init();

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
  store_read = ble_hs_cfg.store_read_cb;
  if (store_read != NULL) ble_hs_cfg.store_read_cb = store_read_check;
  dump_cccds();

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

  ble_npl_callout_init(&adv_callout, nimble_port_get_dflt_eventq(), adv_resume, NULL);
  ble_npl_callout_init(&tick_callout, nimble_port_get_dflt_eventq(), tick, NULL);
  ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(TICK_MS));

  for ( ;;) {
    ble_npl_eventq_run(nimble_port_get_dflt_eventq());
  }
  return 0;
}
