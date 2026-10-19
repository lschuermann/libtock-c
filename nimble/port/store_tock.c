// Persists NimBLE's bond store (`ble_store_config`) in Tock's key-value store.
//
// `ble_store_config` keeps bonds and CCCDs in RAM and calls the
// `ble_store_config_persist_*` hooks after every change. Upstream implements
// them over Mynewt's config subsystem. This file implements them over the
// kernel's KV driver instead: each of the three tables is one key, written as
// a compact record list behind a format byte. Writes are deferred to an
// event, so the several changes of one pairing reach flash together, and a
// table is only written if its contents differ from what is stored.

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <libtock-sync/storage/kv.h>

#include "host/ble_hs.h"
#include "syscfg/syscfg.h"

// Uses `MYNEWT_VAL` from syscfg.h, so it comes after it.
#include "ble_store_config_priv.h"

#define FORMAT_VERSION 1

// Serialized sizes: address type and value, key size, EDIV, Rand, LTK, IRK,
// CSRK, flags; and address type and value, handle, flags, value_changed.
#define SEC_LEN  (1 + 6 + 1 + 2 + 8 + 16 + 16 + 16 + 1)
#define CCCD_LEN (1 + 6 + 2 + 2 + 1)

#define MAX_BONDS MYNEWT_VAL(BLE_STORE_MAX_BONDS)
#define MAX_CCCDS MYNEWT_VAL(BLE_STORE_MAX_CCCDS)
#define BUF_LEN   (1 + (MAX_BONDS * SEC_LEN > MAX_CCCDS * CCCD_LEN ? \
                        MAX_BONDS * SEC_LEN : MAX_CCCDS * CCCD_LEN))

enum table { OUR_SECS, PEER_SECS, CCCDS, TABLES };

static const char* const keys[TABLES] = {"nimble/our_secs", "nimble/peer_secs", "nimble/cccds"};

static bool kv_present;
static uint8_t buf[BUF_LEN];
// Hash of each table as last loaded or written, to skip unchanged writes.
static uint32_t stored_hash[TABLES];
static uint8_t dirty;
static struct ble_npl_event persist_ev;

static uint32_t fnv1a(const uint8_t* data, uint32_t len) {
  uint32_t h = 2166136261u;
  for (uint32_t i = 0; i < len; i++) {
    h = (h ^ data[i]) * 16777619u;
  }
  return h;
}

static uint8_t* put(uint8_t* p, const void* src, uint32_t len) {
  memcpy(p, src, len);
  return p + len;
}

static const uint8_t* get(const uint8_t* p, void* dst, uint32_t len) {
  memcpy(dst, p, len);
  return p + len;
}

static uint8_t* put_sec(uint8_t* p, const struct ble_store_value_sec* s) {
  p    = put(p, &s->peer_addr.type, 1);
  p    = put(p, s->peer_addr.val, 6);
  p    = put(p, &s->key_size, 1);
  p    = put(p, &s->ediv, 2);
  p    = put(p, &s->rand_num, 8);
  p    = put(p, s->ltk, 16);
  p    = put(p, s->irk, 16);
  p    = put(p, s->csrk, 16);
  *p++ = s->ltk_present | s->irk_present << 1 | s->csrk_present << 2 |
         s->authenticated << 3 | s->sc << 4;
  return p;
}

static const uint8_t* get_sec(const uint8_t* p, struct ble_store_value_sec* s) {
  memset(s, 0, sizeof(*s));
  p = get(p, &s->peer_addr.type, 1);
  p = get(p, s->peer_addr.val, 6);
  p = get(p, &s->key_size, 1);
  p = get(p, &s->ediv, 2);
  p = get(p, &s->rand_num, 8);
  p = get(p, s->ltk, 16);
  p = get(p, s->irk, 16);
  p = get(p, s->csrk, 16);
  uint8_t flags = *p++;
  s->ltk_present   = flags & 1;
  s->irk_present   = flags >> 1 & 1;
  s->csrk_present  = flags >> 2 & 1;
  s->authenticated = flags >> 3 & 1;
  s->sc = flags >> 4 & 1;
  return p;
}

static uint8_t* put_cccd(uint8_t* p, const struct ble_store_value_cccd* c) {
  p    = put(p, &c->peer_addr.type, 1);
  p    = put(p, c->peer_addr.val, 6);
  p    = put(p, &c->chr_val_handle, 2);
  p    = put(p, &c->flags, 2);
  *p++ = c->value_changed;
  return p;
}

static const uint8_t* get_cccd(const uint8_t* p, struct ble_store_value_cccd* c) {
  memset(c, 0, sizeof(*c));
  p = get(p, &c->peer_addr.type, 1);
  p = get(p, c->peer_addr.val, 6);
  p = get(p, &c->chr_val_handle, 2);
  p = get(p, &c->flags, 2);
  c->value_changed = *p++ & 1;
  return p;
}

// Serializes table `t` into `buf` and returns its length.
static uint32_t serialize(enum table t) {
  uint8_t* p = buf;
  *p++ = FORMAT_VERSION;
  switch (t) {
    case OUR_SECS:
      for (int i = 0; i < ble_store_config_num_our_secs; i++) {
        p = put_sec(p, &ble_store_config_our_secs[i]);
      }
      break;
    case PEER_SECS:
      for (int i = 0; i < ble_store_config_num_peer_secs; i++) {
        p = put_sec(p, &ble_store_config_peer_secs[i]);
      }
      break;
    case CCCDS:
      for (int i = 0; i < ble_store_config_num_cccds; i++) {
        p = put_cccd(p, &ble_store_config_cccds[i]);
      }
      break;
    default:
      break;
  }
  return p - buf;
}

// Restores table `t` from the `len` bytes in `buf`. Returns the number of
// entries, or -1 if the data is not a valid table.
static int deserialize(enum table t, uint32_t len) {
  uint32_t entry = t == CCCDS ? CCCD_LEN : SEC_LEN;
  int max        = t == CCCDS ? MAX_CCCDS : MAX_BONDS;
  if (len < 1 || buf[0] != FORMAT_VERSION || (len - 1) % entry != 0) return -1;
  int n = (len - 1) / entry;
  if (n > max) return -1;

  const uint8_t* p = buf + 1;
  for (int i = 0; i < n; i++) {
    switch (t) {
      case OUR_SECS:  p = get_sec(p, &ble_store_config_our_secs[i]);
        break;
      case PEER_SECS: p = get_sec(p, &ble_store_config_peer_secs[i]);
        break;
      case CCCDS:     p = get_cccd(p, &ble_store_config_cccds[i]);
        break;
      default:        break;
    }
  }
  switch (t) {
    case OUR_SECS:  ble_store_config_num_our_secs = n;
      break;
    case PEER_SECS: ble_store_config_num_peer_secs = n;
      break;
    case CCCDS:     ble_store_config_num_cccds = n;
      break;
    default:        break;
  }
  return n;
}

static returncode_t kv_write(enum table t, uint32_t len) {
  const uint8_t* key = (const uint8_t*)keys[t];
  returncode_t rc    = libtocksync_kv_set(key, strlen(keys[t]), buf, len);
  if (rc == RETURNCODE_SUCCESS) return rc;
  // The store may be full of replaced values; reclaim them and retry once.
  printf("[store] writing %s failed: %d, collecting garbage\n", keys[t], rc);
  rc = libtocksync_kv_garbage_collect();
  if (rc != RETURNCODE_SUCCESS) return rc;
  return libtocksync_kv_set(key, strlen(keys[t]), buf, len);
}

static void persist_event(struct ble_npl_event* ev __attribute__((unused))) {
  for (enum table t = 0; t < TABLES; t++) {
    if (!(dirty & 1 << t)) continue;
    dirty &= ~(1 << t);

    uint32_t len  = serialize(t);
    uint32_t hash = fnv1a(buf, len);
    if (hash == stored_hash[t]) {
      printf("[store] %s unchanged, not written\n", keys[t]);
      continue;
    }
    returncode_t rc = kv_write(t, len);
    if (rc != RETURNCODE_SUCCESS) {
      printf("[store] writing %s failed: %d\n", keys[t], rc);
      continue;
    }
    stored_hash[t] = hash;
    printf("[store] wrote %s: %lu bytes\n", keys[t], (unsigned long)len);
  }
}

static int schedule(enum table t) {
  if (!kv_present) return 0;
  dirty |= 1 << t;
  ble_npl_eventq_put(ble_npl_eventq_dflt_get(), &persist_ev);
  return 0;
}

int ble_store_config_persist_our_secs(void) {
  return schedule(OUR_SECS);
}

int ble_store_config_persist_peer_secs(void) {
  return schedule(PEER_SECS);
}

int ble_store_config_persist_cccds(void) {
  return schedule(CCCDS);
}

void ble_store_config_conf_init(void) {
  kv_present = libtocksync_kv_exists();
  if (!kv_present) {
    printf("[store] no KV driver, bonds are kept in RAM only\n");
    return;
  }
  ble_npl_event_init(&persist_ev, persist_event, NULL);

  for (enum table t = 0; t < TABLES; t++) {
    uint32_t len    = 0;
    returncode_t rc = libtocksync_kv_get((const uint8_t*)keys[t], strlen(keys[t]), buf,
                                         sizeof(buf), &len);
    if (rc != RETURNCODE_SUCCESS) {
      // Most likely nothing stored yet. An empty table then needs no write.
      printf("[store] %s not loaded: %d\n", keys[t], rc);
      stored_hash[t] = fnv1a((const uint8_t[]) {FORMAT_VERSION}, 1);
      continue;
    }
    int n = deserialize(t, len);
    if (n < 0) {
      printf("[store] %s: %lu bytes of unknown format, ignored\n", keys[t], (unsigned long)len);
      continue;
    }
    stored_hash[t] = fnv1a(buf, len);
    printf("[store] loaded %s: %d entries\n", keys[t], n);
  }
}
