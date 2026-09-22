#ifndef _NIMBLE_NPL_OS_H_
#define _NIMBLE_NPL_OS_H_

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_NPL_OS_ALIGNMENT 4
#define BLE_NPL_TIME_FOREVER UINT32_MAX

typedef uint32_t ble_npl_time_t;
typedef int32_t ble_npl_stime_t;

struct ble_npl_event {
  bool ev_queued;
  ble_npl_event_fn* ev_cb;
  void* ev_arg;
  struct ble_npl_event* ev_next;
};

struct ble_npl_eventq {
  struct ble_npl_event* head;
  struct ble_npl_event* tail;
  bool inited;
};

struct ble_npl_callout {
  struct ble_npl_event c_ev;
  struct ble_npl_eventq* c_evq;
  ble_npl_time_t c_deadline;
  bool c_active;
  struct ble_npl_callout* c_next;
};

struct ble_npl_mutex {
  int unused;
};

struct ble_npl_sem {
  uint16_t count;
};

struct ble_npl_eventq* ble_npl_eventq_dflt_get(void);
void ble_npl_eventq_run(struct ble_npl_eventq* evq);

// Runs one iteration of the cooperative scheduler: drains the controller's
// packet queue, expires callouts, and blocks in yield() for at most
// `max_wait_ms` if there is nothing to do.
void tock_npl_pump(uint32_t max_wait_ms);

#ifdef __cplusplus
}
#endif

#endif
