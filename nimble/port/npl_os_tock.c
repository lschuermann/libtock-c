#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nimble/nimble_npl.h"
#include "nimble/nimble_port.h"

#include <libtock/peripherals/syscalls/alarm_syscalls.h>
#include <libtock/tock.h>

void tock_hci_rx_pump(void);

static struct ble_npl_callout* callouts;
// Counts events put on any queue, so that the pump can tell whether it queued
// work that its caller has yet to run.
static uint32_t events_put;

static uint32_t alarm_freq;
static uint32_t last_ticks;
static uint32_t ms_now;
static uint32_t ticks_rem;

static void alarm_upcall(int a __attribute__((unused)), int b __attribute__((unused)),
                         int c __attribute__((unused)), void* d __attribute__((unused))) {}

static void time_init(void) {
  libtock_alarm_command_get_frequency(&alarm_freq);
  if (alarm_freq == 0) alarm_freq = 32768;
  libtock_alarm_command_read(&last_ticks);
  libtock_alarm_set_upcall(alarm_upcall, NULL);
}

uint32_t ble_npl_time_get(void) {
  uint32_t now;
  if (alarm_freq == 0) time_init();
  libtock_alarm_command_read(&now);
  uint32_t delta = now - last_ticks;
  last_ticks = now;
  uint64_t num = (uint64_t)delta * 1000 + ticks_rem;
  ms_now    += (uint32_t)(num / alarm_freq);
  ticks_rem  = (uint32_t)(num % alarm_freq);
  return ms_now;
}

bool ble_npl_os_started(void) {
  return true;
}

void* ble_npl_get_current_task_id(void) {
  return NULL;
}

void ble_npl_eventq_init(struct ble_npl_eventq* evq) {
  evq->head   = NULL;
  evq->tail   = NULL;
  evq->inited = true;
}

// The host's queue, which the application runs. Callouts created without a
// queue post to it, and so does NimBLE's own code that asks for the default.
struct ble_npl_eventq* ble_npl_eventq_dflt_get(void) {
  return nimble_port_get_dflt_eventq();
}

void ble_npl_eventq_put(struct ble_npl_eventq* evq, struct ble_npl_event* ev) {
  if (ev->ev_queued) return;
  events_put++;
  ev->ev_queued = true;
  ev->ev_next   = NULL;
  if (evq->tail) {
    evq->tail->ev_next = ev;
  } else {
    evq->head = ev;
  }
  evq->tail = ev;
}

static struct ble_npl_event* eventq_pop(struct ble_npl_eventq* evq) {
  struct ble_npl_event* ev = evq->head;
  if (!ev) return NULL;
  evq->head = ev->ev_next;
  if (!evq->head) evq->tail = NULL;
  ev->ev_queued = false;
  ev->ev_next   = NULL;
  return ev;
}

void ble_npl_eventq_remove(struct ble_npl_eventq* evq, struct ble_npl_event* ev) {
  struct ble_npl_event** link = &evq->head;
  struct ble_npl_event* prev  = NULL;
  while (*link) {
    if (*link == ev) {
      *link = ev->ev_next;
      if (evq->tail == ev) evq->tail = prev;
      ev->ev_queued = false;
      ev->ev_next   = NULL;
      return;
    }
    prev = *link;
    link = &(*link)->ev_next;
  }
}

static void callouts_expire(void) {
  uint32_t now = ble_npl_time_get();
  for (struct ble_npl_callout* co = callouts; co; co = co->c_next) {
    if (co->c_active && (int32_t)(now - co->c_deadline) >= 0) {
      co->c_active = false;
      ble_npl_eventq_put(co->c_evq, &co->c_ev);
    }
  }
}

// Milliseconds until the nearest armed callout, or `cap` if none is sooner.
static uint32_t next_deadline_in(uint32_t cap) {
  uint32_t now = ble_npl_time_get();
  for (struct ble_npl_callout* co = callouts; co; co = co->c_next) {
    if (!co->c_active) continue;
    int32_t d = (int32_t)(co->c_deadline - now);
    if (d < 0) d = 0;
    if ((uint32_t)d < cap) cap = (uint32_t)d;
  }
  return cap;
}

void tock_npl_pump(uint32_t max_wait_ms) {
  uint32_t put_before = events_put;
  tock_hci_rx_pump();
  callouts_expire();

  if (max_wait_ms == 0) return;
  // An expired callout or a received packet may have queued an event. Sleeping
  // now would delay it until the next upcall or the end of the wait.
  if (events_put != put_before) return;

  uint32_t wait = next_deadline_in(max_wait_ms);
  if (wait == 0) return;
  if (wait > 1000) wait = 1000;

  uint32_t dt = (uint32_t)(((uint64_t)wait * alarm_freq) / 1000);
  if (dt == 0) dt = 1;
  uint32_t actual;
  libtock_alarm_command_set_relative(dt, &actual);
  // Wakes on the alarm or on an upcall from the HCI driver, whichever first.
  yield();
  libtock_alarm_command_stop();
  // Hand over what the upcall delivered before the caller waits again.
  tock_hci_rx_pump();
  callouts_expire();
}

struct ble_npl_event* ble_npl_eventq_get(struct ble_npl_eventq* evq, ble_npl_time_t tmo) {
  uint32_t start = ble_npl_time_get();
  for (;;) {
    callouts_expire();
    struct ble_npl_event* ev = eventq_pop(evq);
    if (ev) return ev;
    if (tmo == 0) return NULL;
    if (tmo != BLE_NPL_TIME_FOREVER) {
      uint32_t elapsed = ble_npl_time_get() - start;
      if (elapsed >= tmo) return NULL;
      tock_npl_pump(tmo - elapsed);
    } else {
      tock_npl_pump(1000);
    }
  }
}

void ble_npl_eventq_run(struct ble_npl_eventq* evq) {
  struct ble_npl_event* ev = ble_npl_eventq_get(evq, BLE_NPL_TIME_FOREVER);
  if (ev) ble_npl_event_run(ev);
}

bool ble_npl_eventq_is_empty(struct ble_npl_eventq* evq) {
  return evq->head == NULL;
}

void ble_npl_event_init(struct ble_npl_event* ev, ble_npl_event_fn* fn, void* arg) {
  ev->ev_queued = false;
  ev->ev_cb     = fn;
  ev->ev_arg    = arg;
  ev->ev_next   = NULL;
}

void ble_npl_event_run(struct ble_npl_event* ev) {
  if (ev->ev_cb) ev->ev_cb(ev);
}

bool ble_npl_event_is_queued(struct ble_npl_event* ev) {
  return ev->ev_queued;
}

void* ble_npl_event_get_arg(struct ble_npl_event* ev) {
  return ev->ev_arg;
}

void ble_npl_event_set_arg(struct ble_npl_event* ev, void* arg) {
  ev->ev_arg = arg;
}

// The application is single threaded and Tock only delivers upcalls at yield
// points, so mutexes have nothing to protect.
ble_npl_error_t ble_npl_mutex_init(struct ble_npl_mutex* mu __attribute__((unused))) {
  return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_mutex_pend(struct ble_npl_mutex* mu __attribute__((unused)),
                                   ble_npl_time_t timeout __attribute__((unused))) {
  return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_mutex_release(struct ble_npl_mutex* mu __attribute__((unused))) {
  return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_sem_init(struct ble_npl_sem* sem, uint16_t tokens) {
  sem->count = tokens;
  return BLE_NPL_OK;
}

// The token is posted by the HCI receive path, which only runs inside
// tock_npl_pump(), so pending on a semaphore has to drive that pump itself.
ble_npl_error_t ble_npl_sem_pend(struct ble_npl_sem* sem, ble_npl_time_t timeout) {
  uint32_t start = ble_npl_time_get();
  for (;;) {
    if (sem->count > 0) {
      sem->count--;
      return BLE_NPL_OK;
    }
    if (timeout == 0) return BLE_NPL_TIMEOUT;
    if (timeout != BLE_NPL_TIME_FOREVER) {
      uint32_t elapsed = ble_npl_time_get() - start;
      if (elapsed >= timeout) return BLE_NPL_TIMEOUT;
      tock_npl_pump(timeout - elapsed);
    } else {
      tock_npl_pump(1000);
    }
  }
}

ble_npl_error_t ble_npl_sem_release(struct ble_npl_sem* sem) {
  sem->count++;
  return BLE_NPL_OK;
}

uint16_t ble_npl_sem_get_count(struct ble_npl_sem* sem) {
  return sem->count;
}

void ble_npl_callout_init(struct ble_npl_callout* c, struct ble_npl_eventq* evq,
                          ble_npl_event_fn* ev_cb, void* ev_arg) {
  ble_npl_event_init(&c->c_ev, ev_cb, ev_arg);
  c->c_evq    = evq ? evq : ble_npl_eventq_dflt_get();
  c->c_active = false;

  for (struct ble_npl_callout* co = callouts; co; co = co->c_next) {
    if (co == c) return;
  }
  c->c_next = callouts;
  callouts  = c;
}

ble_npl_error_t ble_npl_callout_reset(struct ble_npl_callout* c, ble_npl_time_t ticks) {
  c->c_deadline = ble_npl_time_get() + ticks;
  c->c_active   = true;
  return BLE_NPL_OK;
}

void ble_npl_callout_stop(struct ble_npl_callout* co) {
  co->c_active = false;
  ble_npl_eventq_remove(co->c_evq, &co->c_ev);
}

bool ble_npl_callout_is_active(struct ble_npl_callout* c) {
  return c->c_active;
}

ble_npl_time_t ble_npl_callout_get_ticks(struct ble_npl_callout* co) {
  return co->c_deadline;
}

ble_npl_time_t ble_npl_callout_remaining_ticks(struct ble_npl_callout* co, ble_npl_time_t now) {
  if (!co->c_active) return 0;
  int32_t d = (int32_t)(co->c_deadline - now);
  return d < 0 ? 0 : (ble_npl_time_t)d;
}

void ble_npl_callout_set_arg(struct ble_npl_callout* co, void* arg) {
  co->c_ev.ev_arg = arg;
}

ble_npl_error_t ble_npl_time_ms_to_ticks(uint32_t ms, ble_npl_time_t* out_ticks) {
  *out_ticks = ms;
  return BLE_NPL_OK;
}

ble_npl_error_t ble_npl_time_ticks_to_ms(ble_npl_time_t ticks, uint32_t* out_ms) {
  *out_ms = ticks;
  return BLE_NPL_OK;
}

ble_npl_time_t ble_npl_time_ms_to_ticks32(uint32_t ms) {
  return ms;
}

uint32_t ble_npl_time_ticks_to_ms32(ble_npl_time_t ticks) {
  return ticks;
}

void ble_npl_time_delay(ble_npl_time_t ticks) {
  uint32_t start = ble_npl_time_get();
  while (ble_npl_time_get() - start < ticks) {
    tock_npl_pump(ticks);
  }
}

uint32_t ble_npl_hw_enter_critical(void) {
  return 0;
}

void ble_npl_hw_exit_critical(uint32_t ctx __attribute__((unused))) {}

bool ble_npl_hw_is_in_critical(void) {
  return false;
}
