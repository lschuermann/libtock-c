#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "os/os_mbuf.h"
#include "nimble/ble.h"
#include "nimble/hci_common.h"
#include "nimble/transport.h"
#include "nimble/transport/hci_h4.h"

#include <libtock/tock.h>
#include <libtock/util/streaming_process_slice.h>

#define HCI_DRIVER_NUM 0x30009

#define CMD_TX        1
#define CMD_RX_RESUME 2

#define UPCALL_RX       0
#define UPCALL_TX_READY 1

#define RO_TX 0
#define RW_RX 0

#define PACKET_MAX 259

// The kernel keeps no packet queue of its own: anything it cannot append here
// stays inside the controller. These two buffers are the only place received
// packets land, so they must be large enough for a burst.
#define RX_DATA 1024

static struct hci_h4_sm h4sm;
static streaming_process_slice_state_t rx_stream;
static uint8_t rx_buf_a[STREAMING_PROCESS_SLICE_HEADER_LEN + RX_DATA];
static uint8_t rx_buf_b[STREAMING_PROCESS_SLICE_HEADER_LEN + RX_DATA];
static volatile int rx_signalled;
static bool tx_ready;
static uint8_t tx_buf[PACKET_MAX];

// Debug counters for applications: ACL packets handed to the controller, and
// those it reported done in Number Of Completed Packets events. Their
// difference is what the controller holds, until a disconnection discards
// the rest without reporting them.
uint32_t tock_hci_acl_sent;
uint32_t tock_hci_acl_completed;

static void count_completed(const uint8_t* evt) {
  // Event code, parameter length, number of handles, then a (handle, count)
  // pair of little-endian u16s per handle.
  if (evt[0] != BLE_HCI_EVCODE_NUM_COMP_PKTS) return;
  uint8_t n = evt[2];
  if (evt[1] < 1 + 4 * n) return;
  for (uint8_t i = 0; i < n; i++) {
    const uint8_t* pair     = &evt[3 + 4 * i];
    tock_hci_acl_completed += pair[2] | (pair[3] << 8);
  }
}

static void rx_upcall(int a __attribute__((unused)), int b __attribute__((unused)),
                      int c __attribute__((unused)), void* d __attribute__((unused))) {
  rx_signalled = 1;
}

static void tx_ready_upcall(int a __attribute__((unused)), int b __attribute__((unused)),
                            int c __attribute__((unused)), void* d __attribute__((unused))) {
  tx_ready = true;
}

static int frame_cb(uint8_t pkt_type, void* data) {
  switch (pkt_type) {
    case HCI_H4_EVT:
      count_completed(data);
      return ble_transport_to_hs_evt(data);
    case HCI_H4_ACL:
      return ble_transport_to_hs_acl(data);
    default:
      return -1;
  }
}

static int tx_packet(uint16_t len) {
  if (len > PACKET_MAX) return BLE_ERR_MEM_CAPACITY;
  // The kernel accepts one packet at a time. It answers BUSY while the
  // previous packet is in flight or the controller starts, and schedules the
  // TX-ready upcall when it can accept the next one.
  for (;;) {
    tx_ready = false;
    returncode_t rc = tock_command_return_novalue_to_returncode(
      command(HCI_DRIVER_NUM, CMD_TX, len, 0));
    if (rc == RETURNCODE_SUCCESS) return 0;
    if (rc != RETURNCODE_EBUSY) return BLE_ERR_MEM_CAPACITY;
    yield_for(&tx_ready);
  }
}

void tock_hci_rx_pump(void) {
  if (!rx_signalled) return;
  rx_signalled = 0;

  uint8_t* cur;
  uint32_t remaining;
  bool exceeded;
  if (streaming_process_slice_get_and_swap(&rx_stream, &cur, &remaining, &exceeded)
      != RETURNCODE_SUCCESS) {
    return;
  }

  // Each packet is length-prefixed, so a packet the kernel had to drop does
  // not desynchronise the ones after it.
  while (remaining >= sizeof(uint16_t)) {
    uint16_t len;
    memcpy(&len, cur, sizeof(len));
    cur       += sizeof(len);
    remaining -= sizeof(len);
    if (len > remaining) break;
    hci_h4_sm_rx(&h4sm, cur, len);
    cur       += len;
    remaining -= len;
  }

  if (exceeded) {
    printf("[hci] RX buffer too small, packets dropped\n");
  }

  // The kernel stops reception when the buffer runs out of room. It resumes
  // reception into the empty buffer that the swap installed.
  syscall_return_t r = command(HCI_DRIVER_NUM, CMD_RX_RESUME, 0, 0);
  (void)r;
}

void ble_transport_ll_init(void) {
  hci_h4_sm_init(&h4sm, &hci_h4_allocs_from_ll, frame_cb);

  returncode_t res = streaming_process_slice_init(
    &rx_stream, HCI_DRIVER_NUM, RW_RX,
    rx_buf_a, sizeof(rx_buf_a), rx_buf_b, sizeof(rx_buf_b));
  if (res != RETURNCODE_SUCCESS) {
    printf("[hci] failed to init receive stream: %d\n", res);
    return;
  }

  allow_readonly(HCI_DRIVER_NUM, RO_TX, tx_buf, sizeof(tx_buf));
  subscribe(HCI_DRIVER_NUM, UPCALL_RX, rx_upcall, NULL);
  subscribe(HCI_DRIVER_NUM, UPCALL_TX_READY, tx_ready_upcall, NULL);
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
    if (rc == 0) tock_hci_acl_sent++;
  }
  os_mbuf_free_chain(om);
  return rc;
}

int ble_transport_to_ll_iso_impl(struct os_mbuf* om) {
  os_mbuf_free_chain(om);
  return BLE_ERR_UNSUPPORTED;
}
