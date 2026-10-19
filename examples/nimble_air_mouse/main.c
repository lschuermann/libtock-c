// BLE HID "air mouse": moves the pointer of a paired host with the board's
// gyroscope while the BOOT button is held.
//
// The device is always connectable and accepts any pairing request (Just
// Works, no I/O). It exposes a single HID-over-GATT service with a relative
// mouse report. Every TICK_MS it reads the button, the gyroscope and the
// accelerometer. While the button is pressed, it sends the rotation since the
// last tick as pointer motion. While it is released and the board is still,
// it refines the gyroscope's zero-rate offset.
//
// The rotation is split along gravity, as measured by the accelerometer:
// rotation around the vertical moves the pointer left/right, rotation around
// the horizontal axis across the pointing direction moves it up/down. This
// keeps the mapping the same however the board is rolled in the hand.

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

#define DEVICE_NAME "Tock Air Mouse"
#define APPEARANCE_MOUSE 0x03C2

// Sampling and report period. 15 ms is a common HID connection interval.
#define TICK_MS 15
// Pointer counts per degree of rotation.
#define COUNTS_PER_DEG 20
// Rotation below this rate (milli-degrees per second) is treated as noise.
#define DEADZONE_MDPS 1500
// Gyroscope samples averaged at boot to estimate its zero-rate offset.
#define CALIBRATION_SAMPLES 32
// While released, the board counts as still if every gyroscope axis is
// within this rate (milli-degrees per second) of the current offset.
#define STILL_MDPS 3000
// While still, the offset moves 1/BIAS_TRACKING of the way towards each
// sample.
#define BIAS_TRACKING 32
// Weight of each accelerometer sample in the gravity estimate. Smoothing
// keeps hand acceleration from tilting the estimate.
#define GRAVITY_ALPHA 0.1f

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

static int gyro_bias[3];
// Smoothed accelerometer reading in milli-g. At rest it points up.
static float gravity[3];
static int acc_x, acc_y;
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

// Converts a rotation rate into pointer counts for one tick, keeping the
// fraction in `acc` (in millionths of a count) for the next one.
static int to_counts(int mdps, int* acc) {
  if (abs(mdps) < DEADZONE_MDPS) mdps = 0;
  *acc += mdps * TICK_MS * COUNTS_PER_DEG;
  int counts = *acc / 1000000;
  if (counts > 127) counts = 127;
  if (counts < -127) counts = -127;
  *acc -= counts * 1000000;
  return counts;
}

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

// Splits the rotation rate `g` into the rates at which `forward` turns
// left/right (yaw) and up/down (pitch). Rotation around `forward` itself
// (roll) turns it neither way. Returns false if gravity is unknown or the
// board points straight up or down.
static bool yaw_pitch(const int g[3], float* yaw, float* pitch) {
  float up[3] = {gravity[0], gravity[1], gravity[2]};
  if (!normalize(up)) return false;
  // Horizontal, at a right angle to the pointing direction: rotation around
  // it tilts `forward` up or down.
  float across[3];
  cross(up, forward, across);
  if (!normalize(across)) return false;
  // At a right angle to both, i.e. the vertical tilted along with `forward`:
  // rotation around it turns `forward` left or right.
  float turn[3];
  cross(forward, across, turn);
  float w[3] = {g[0], g[1], g[2]};
  *yaw   = dot(w, turn);
  *pitch = dot(w, across);
  return true;
}

// Returns the milliseconds since `t0`, and reports them if `what` was slow.
static uint32_t took(const char* what, uint32_t t0) {
  uint32_t ms = ble_npl_time_get() - t0;
  if (ms > SLOW_MS) printf("[mouse] slow: %s took %lu ms\n", what, (unsigned long)ms);
  return ms;
}

static void tick(struct ble_npl_event* ev __attribute__((unused))) {
  ble_npl_callout_reset(&tick_callout, ble_npl_time_ms_to_ticks32(TICK_MS));

  uint32_t now = ble_npl_time_get();
  if (last_tick != 0 && now - last_tick > TICK_MS + SLOW_MS) {
    printf("[mouse] slow: %lu ms since the last tick\n", (unsigned long)(now - last_tick));
  }
  last_tick = now;

  int pressed = 0;
  libtock_button_read(0, &pressed);
  if (pressed != was_pressed) {
    was_pressed = pressed;
    acc_x       = acc_y = 0;
    printf("[mouse] BOOT button %s%s\n", pressed ? "pressed" : "released",
           pressed && !notify_enabled ? " (no host subscribed, not sending)" : "");
    if (pressed) {
      printf("[mouse] gyro offset x=%d y=%d z=%d mdps, gravity x=%d y=%d z=%d mg\n",
             gyro_bias[0], gyro_bias[1], gyro_bias[2],
             (int)gravity[0], (int)gravity[1], (int)gravity[2]);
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
  for (int i = 0; i < 3; i++) {
    last_raw[i] = g[i];
    gravity[i] += GRAVITY_ALPHA * (a[i] - gravity[i]);
    g[i]       -= gyro_bias[i];
  }

  if (!pressed) {
    if (abs(g[0]) < STILL_MDPS && abs(g[1]) < STILL_MDPS && abs(g[2]) < STILL_MDPS) {
      for (int i = 0; i < 3; i++) gyro_bias[i] += g[i] / BIAS_TRACKING;
    }
    stat_repeats = 0;
    return;
  }

  float yaw = 0, pitch = 0;
  if (!yaw_pitch(g, &yaw, &pitch)) return;
  int dx = to_counts(-(int)yaw, &acc_x);
  int dy = to_counts((int)pitch, &acc_y);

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

static void calibrate_gyro(void) {
  printf("[mouse] calibrating the gyroscope, keep the board still\n");
  int sum[3] = {0};
  for (int n = 0; n < CALIBRATION_SAMPLES; n++) {
    int g[3];
    returncode_t rc = libtocksync_ninedof_read_gyroscope(&g[0], &g[1], &g[2]);
    if (rc != RETURNCODE_SUCCESS) {
      printf("[mouse] gyroscope read failed: %d, using no offset\n", rc);
      return;
    }
    for (int i = 0; i < 3; i++) sum[i] += g[i];
  }
  for (int i = 0; i < 3; i++) gyro_bias[i] = sum[i] / CALIBRATION_SAMPLES;
  int a[3];
  if (libtocksync_ninedof_read_accelerometer(&a[0], &a[1], &a[2]) == RETURNCODE_SUCCESS) {
    for (int i = 0; i < 3; i++) gravity[i] = a[i];
  }
  printf("[mouse] gyroscope offset x=%d y=%d z=%d mdps, gravity x=%d y=%d z=%d mg\n",
         gyro_bias[0], gyro_bias[1], gyro_bias[2],
         (int)gravity[0], (int)gravity[1], (int)gravity[2]);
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
  calibrate_gyro();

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
