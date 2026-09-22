#include <stdint.h>
#include <string.h>

#include "os/os_mbuf.h"
#include "nimble/ble.h"
#include "nimble/hci_common.h"
#include "nimble/transport.h"
#include "nimble/transport/hci_h4.h"

#include <libtock/tock.h>

#define HCI_DRIVER_NUM 0x30001

#define CMD_TX 1
#define CMD_RX 2

#define RO_TX 0
#define RW_RX 0

#define PACKET_MAX 259

static struct hci_h4_sm h4sm;
static uint8_t rx_buf[PACKET_MAX];
static uint8_t tx_buf[PACKET_MAX];

static void hci_upcall(int a __attribute__((unused)), int b __attribute__((unused)),
                       int c __attribute__((unused)), void* d __attribute__((unused))) {}

static int frame_cb(uint8_t pkt_type, void* data) {
  switch (pkt_type) {
    case HCI_H4_EVT:
      return ble_transport_to_hs_evt(data);
    case HCI_H4_ACL:
      return ble_transport_to_hs_acl(data);
    default:
      return -1;
  }
}

static int tx_packet(uint16_t len) {
  if (len > PACKET_MAX) return BLE_ERR_MEM_CAPACITY;
  syscall_return_t r = command(HCI_DRIVER_NUM, CMD_TX, len, 0);
  return tock_command_return_novalue_to_returncode(r) == RETURNCODE_SUCCESS
         ? 0 : BLE_ERR_MEM_CAPACITY;
}

void tock_hci_rx_pump(void) {
  for (;;) {
    uint32_t len = 0;
    syscall_return_t r = command(HCI_DRIVER_NUM, CMD_RX, 0, 0);
    if (tock_command_return_u32_to_returncode(r, &len) != RETURNCODE_SUCCESS) return;
    if (len == 0) return;
    hci_h4_sm_rx(&h4sm, rx_buf, (uint16_t)len);
  }
}

void ble_transport_ll_init(void) {
  hci_h4_sm_init(&h4sm, &hci_h4_allocs_from_ll, frame_cb);
  allow_readwrite(HCI_DRIVER_NUM, RW_RX, rx_buf, sizeof(rx_buf));
  allow_readonly(HCI_DRIVER_NUM, RO_TX, tx_buf, sizeof(tx_buf));
  subscribe(HCI_DRIVER_NUM, 0, hci_upcall, NULL);
}

int ble_transport_to_ll_cmd_impl(void* buf) {
  uint8_t* cmd = buf;
  uint16_t len = 3 + cmd[2];
  tx_buf[0] = HCI_H4_CMD;
  memcpy(&tx_buf[1], cmd, len);
  int rc = tx_packet(len + 1);
  ble_transport_free(buf);
  return rc;
}

int ble_transport_to_ll_acl_impl(struct os_mbuf* om) {
  uint16_t len = OS_MBUF_PKTLEN(om);
  int rc;
  if (len + 1 > PACKET_MAX) {
    rc = BLE_ERR_MEM_CAPACITY;
  } else {
    tx_buf[0] = HCI_H4_ACL;
    os_mbuf_copydata(om, 0, len, &tx_buf[1]);
    rc = tx_packet(len + 1);
  }
  os_mbuf_free_chain(om);
  return rc;
}

int ble_transport_to_ll_iso_impl(struct os_mbuf* om) {
  os_mbuf_free_chain(om);
  return BLE_ERR_UNSUPPORTED;
}
