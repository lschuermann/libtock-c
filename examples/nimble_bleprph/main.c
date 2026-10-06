#include <stdio.h>
#include <string.h>

#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

void ble_store_config_init(void);

#define DEVICE_NAME "Tock-NimBLE"

// 6e400001-b5a3-f393-e0a9-e50e24dcca9e style vendor service.
static const ble_uuid128_t svc_uuid =
  BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
                   0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x00, 0x10);

static const ble_uuid128_t chr_uuid =
  BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
                   0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x00, 0x10);

static uint8_t counter_value[4];
static uint16_t counter_handle;
static uint8_t own_addr_type;

static int gatt_access(uint16_t conn_handle, uint16_t attr_handle,
                       struct ble_gatt_access_ctxt* ctxt, void* arg);
static void advertise(void);

static const struct ble_gatt_svc_def services[] = {
  {
    .type = BLE_GATT_SVC_TYPE_PRIMARY,
    .uuid = &svc_uuid.u,
    .characteristics = (struct ble_gatt_chr_def[]){
      {
        .uuid = &chr_uuid.u,
        .access_cb = gatt_access,
        .val_handle = &counter_handle,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
      },
      { 0 },
    },
  },
  { 0 },
};

static int gatt_access(uint16_t conn_handle __attribute__((unused)),
                       uint16_t attr_handle __attribute__((unused)),
                       struct ble_gatt_access_ctxt* ctxt,
                       void* arg __attribute__((unused))) {
  switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
      printf("[app] GATT read\n");
      return os_mbuf_append(ctxt->om, counter_value, sizeof(counter_value)) == 0
             ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;

    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
      uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
      if (len > sizeof(counter_value)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
      os_mbuf_copydata(ctxt->om, 0, len, counter_value);
      printf("[app] GATT write, %u bytes: %02x %02x %02x %02x\n", len,
             counter_value[0], counter_value[1], counter_value[2], counter_value[3]);
      return 0;
    }

    default:
      return BLE_ATT_ERR_UNLIKELY;
  }
}

static int gap_event(struct ble_gap_event* event, void* arg __attribute__((unused))) {
  switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
      printf("[app] connect; status=%d handle=%d\n", event->connect.status,
             event->connect.conn_handle);
      if (event->connect.status != 0) advertise();
      break;

    case BLE_GAP_EVENT_DISCONNECT:
      printf("[app] disconnect; reason=%d\n", event->disconnect.reason);
      advertise();
      break;

    case BLE_GAP_EVENT_SUBSCRIBE:
      printf("[app] subscribe; notify=%d\n", event->subscribe.cur_notify);
      break;

    case BLE_GAP_EVENT_MTU:
      printf("[app] mtu update; mtu=%d\n", event->mtu.value);
      break;

    case BLE_GAP_EVENT_ENC_CHANGE: {
      struct ble_gap_conn_desc desc;
      ble_gap_conn_find(event->enc_change.conn_handle, &desc);
      printf("[app] encryption change; status=%d encrypted=%d authenticated=%d bonded=%d\n",
             event->enc_change.status, desc.sec_state.encrypted,
             desc.sec_state.authenticated, desc.sec_state.bonded);
      break;
    }

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
      // The peer lost its keys; forget ours and pair again.
      struct ble_gap_conn_desc desc;
      ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc);
      ble_store_util_delete_peer(&desc.peer_id_addr);
      return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    default:
      break;
  }
  return 0;
}

static void advertise(void) {
  struct ble_hs_adv_fields fields;
  struct ble_gap_adv_params adv_params;
  int rc;

  memset(&fields, 0, sizeof(fields));
  fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  fields.name  = (uint8_t*)DEVICE_NAME;
  fields.name_len = strlen(DEVICE_NAME);
  fields.name_is_complete = 1;
  fields.tx_pwr_lvl_is_present = 1;
  fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

  rc = ble_gap_adv_set_fields(&fields);
  if (rc != 0) {
    printf("[app] adv_set_fields failed: %d\n", rc);
    return;
  }

  memset(&adv_params, 0, sizeof(adv_params));
  adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
  adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

  rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER, &adv_params,
                         gap_event, NULL);
  if (rc != 0) {
    printf("[app] adv_start failed: %d\n", rc);
    return;
  }
  printf("[app] advertising as \"%s\"\n", DEVICE_NAME);
}

static void on_sync(void) {
  int rc = ble_hs_util_ensure_addr(0);
  if (rc != 0) {
    printf("[app] ensure_addr failed: %d\n", rc);
    return;
  }
  rc = ble_hs_id_infer_auto(0, &own_addr_type);
  if (rc != 0) {
    printf("[app] infer_auto failed: %d\n", rc);
    return;
  }

  uint8_t addr[6] = {0};
  ble_hs_id_copy_addr(own_addr_type, addr, NULL);
  printf("[app] host synced; addr type %d %02x:%02x:%02x:%02x:%02x:%02x\n",
         own_addr_type, addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);

  advertise();
}

static void on_reset(int reason) {
  printf("[app] host reset; reason=%d\n", reason);
}

int main(void) {
  printf("\n[app] NimBLE host on Tock, over the kernel's HCI driver\n");

  nimble_port_init();

  ble_hs_cfg.sync_cb = on_sync;
  ble_hs_cfg.reset_cb = on_reset;
  ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
  ble_hs_cfg.sm_bonding = 1;
  ble_hs_cfg.sm_sc = 1;
  ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
  ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

  ble_svc_gap_init();
  ble_svc_gatt_init();
  ble_store_config_init();

  int rc = ble_gatts_count_cfg(services);
  if (rc != 0) {
    printf("[app] gatts_count_cfg failed: %d\n", rc);
    return 1;
  }
  rc = ble_gatts_add_svcs(services);
  if (rc != 0) {
    printf("[app] gatts_add_svcs failed: %d\n", rc);
    return 1;
  }

  rc = ble_svc_gap_device_name_set(DEVICE_NAME);
  if (rc != 0) printf("[app] device_name_set failed: %d\n", rc);

  for (;;) {
    ble_npl_eventq_run(nimble_port_get_dflt_eventq());
  }
  return 0;
}
