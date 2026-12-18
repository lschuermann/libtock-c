// Spark Drift: tilt the clicker to roll a marble around the screen.
//
// Collect sparks (+10, +6 s) before the clock runs out and don't roll into the
// pits. Every 5 sparks is a new level (+50) with more pits; from level 3 one
// of them drifts. 3 lives.

#include <limits.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include <clicker.h>
#include <u8g2.h>

#include <libtock-sync/sensors/ninedof.h>

// Positions are fixed point, in 1/64 px.
#define F 64
// The playfield starts below the HUD.
#define TOP 10
#define FRAME_MS 33

// `make STATS=1` prints frame timing and tilt statistics to the console once
// a second while playing.
#ifndef SPARK_DRIFT_STATS
#define SPARK_DRIFT_STATS 0
#endif
// Marble radius.
#define R 3
// Accelerometer counts per g.
#define G 16384
// Tilt counts per (1/64 px)/frame^2: 30 deg gives ~0.12 px/frame^2.
#define ACC_DIV 1024
// ~1.4 deg of tilt is ignored, so the marble doesn't creep on sensor noise.
#define DEADZONE 400
#define VMAX (3 * F)
#define HOP_FRAMES 18
#define HOP_COOLDOWN 90
// Times in frames.
#define TIME_START (30 * 30)
#define TIME_SPARK (6 * 30)
#define TIME_MAX (30 * 30)
#define SPARKS_PER_LEVEL 5
#define MAX_PITS 9

typedef struct { int v[3]; } accel_t;

// Which accelerometer axis is screen-right (`a`, with sign `s`) and screen-up
// (`b`, with sign `t`). Learned by the tilt setup once per boot.
typedef struct { int a, s, b, t; } axes_t;

// x/y in F, r in px, vx/vy in F per frame.
typedef struct { int x, y, r, vx, vy; } pit_t;

static u8g2_t* u8g2;
static int best;

static pit_t pits[MAX_PITS];
static int pit_count;

// Division rounding towards zero.
static int tdiv(int x, int d) {
  return x >= 0 ? x / d : -(-x / d);
}

static int clamp(int x, int lo, int hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

// The acceleration in counts (G per g).
static bool accel(accel_t* a) {
  int x, y, z;
  if (libtocksync_ninedof_read_accelerometer(&x, &y, &z) != RETURNCODE_SUCCESS) return false;
  // The driver reports a failed I2C transfer as an all-zero reading. The
  // accelerometer always measures gravity, so it is never all zero.
  if (x == 0 && y == 0 && z == 0) return false;
  // The kernel reports milli-g.
  a->v[0] = x * G / 1000;
  a->v[1] = y * G / 1000;
  a->v[2] = z * G / 1000;
  return true;
}

static bool avg_accel(accel_t* out, int n) {
  int sum[3] = {0, 0, 0};
  int k = 0;
  for (int i = 0; i < n; i++) {
    accel_t a;
    if (accel(&a)) {
      for (int j = 0; j < 3; j++) sum[j] += a.v[j];
      k++;
    }
    clicker_delay_ms(10);
  }
  if (k == 0) return false;
  for (int j = 0; j < 3; j++) out->v[j] = sum[j] / k;
  return true;
}

// --- Tilt setup: which accelerometer axis (and sign) is screen-right and screen-up ---

static int biggest(const int* d, int skip) {
  int best_axis = -1;
  for (int i = 0; i < 3; i++) {
    if (i != skip && (best_axis < 0 || abs(d[i]) > abs(d[best_axis]))) best_axis = i;
  }
  return best_axis;
}

// Live dot that should sit on the lowered edge; DOWN flips both directions if
// it doesn't.
static axes_t check_axes(axes_t axes, const accel_t* zero) {
  // 30 deg of tilt reaches the edge.
  const int span = G / 2;
  clicker_presses();
  while (1) {
    uint32_t t0 = clicker_now();
    accel_t acc;
    u8g2_ClearBuffer(u8g2);
    clicker_text_c("Dot should go to", 0);
    clicker_text_c("the LOW edge", 9);
    u8g2_DrawFrame(u8g2, 0, 19, SCREEN_W, 26);
    if (accel(&acc)) {
      int tx = (acc.v[axes.a] - zero->v[axes.a]) * axes.s;
      int ty = (acc.v[axes.b] - zero->v[axes.b]) * axes.t;
      int x  = clamp(SCREEN_W / 2 + tx * (SCREEN_W / 2) / span, 3, SCREEN_W - 4);
      int y  = clamp(32 - ty * 10 / span, 22, 41);
      u8g2_DrawDisc(u8g2, x, y, R, U8G2_DRAW_ALL);
    }
    clicker_text_c("RIGHT/SIDE: yes", 46);
    clicker_text_c("DOWN: flip", 55);
    u8g2_SendBuffer(u8g2);
    uint32_t p = clicker_presses();
    if (p & KEYS_FIRE) return axes;
    if (p & KEY(BTN_DOWN)) {
      axes.s = -axes.s;
      axes.t = -axes.t;
    }
    clicker_pace(t0, FRAME_MS);
  }
}

static axes_t setup_axes(void) {
  static const char* const steps[] = {"Hold it LEVEL", "Lower RIGHT edge", "Lower TOP edge"};
  char line[24];
  accel_t got[3];
  int dr[3], dt[3];
  int a, b;

  while (1) {
    for (int i = 0; i < 3; i++) {
      clicker_presses();
      bool sampled = false;
      while (!sampled) {
        uint32_t t0 = clicker_now();
        accel_t acc;
        u8g2_ClearBuffer(u8g2);
        snprintf(line, sizeof(line), "TILT SETUP %d/3", i + 1);
        clicker_text_c(line, 0);
        clicker_text_c(steps[i], 16);
        clicker_text_c("then RIGHT/SIDE", 27);
        if (accel(&acc)) {
          // Live readings in 1/100 g: doubles as an IMU check.
          snprintf(line, sizeof(line), "%+4d %+4d %+4d", acc.v[0] * 100 / G, acc.v[1] * 100 / G,
                   acc.v[2] * 100 / G);
          clicker_text_c(line, 46);
        } else {
          clicker_text_c("no IMU data", 46);
        }
        u8g2_SendBuffer(u8g2);
        if ((clicker_presses() & KEYS_FIRE) && avg_accel(&got[i], 16)) sampled = true;
        clicker_pace(t0, FRAME_MS);
      }
    }
    for (int i = 0; i < 3; i++) {
      dr[i] = got[1].v[i] - got[0].v[i];
      dt[i] = got[2].v[i] - got[0].v[i];
    }
    a = biggest(dr, -1);
    b = biggest(dt, a);
    // At least ~7 deg each.
    if (abs(dr[a]) > G / 8 && abs(dt[b]) > G / 8) break;
    u8g2_ClearBuffer(u8g2);
    clicker_text_c("Tilt further,", 20);
    clicker_text_c("try again", 31);
    u8g2_SendBuffer(u8g2);
    clicker_delay_ms(1500);
  }
  axes_t axes = check_axes((axes_t) {a, dr[a] > 0 ? 1 : -1, b, dt[b] > 0 ? 1 : -1}, &got[0]);
  clicker_wait_release();
  return axes;
}

#if SPARK_DRIFT_STATS
// Statistics of the frames since the last print. Times in ms.
static struct {
  uint32_t window_start, last_frame;
  int frames, failed;
  uint32_t max_frame, max_read, max_draw;
  // Tilt, relative to level, before the dead zone.
  int tx_min, tx_max, ty_min, ty_max;
} stats;

static void stats_reset(void) {
  uint32_t now = clicker_now();
  stats = (typeof(stats)) {.window_start = now, .last_frame = now,
                           .tx_min = INT32_MAX, .tx_max = INT32_MIN, .ty_min = INT32_MAX, .ty_max = INT32_MIN};
}

static void stats_tilt(bool ok, int tx, int ty) {
  if (!ok) {
    stats.failed++;
    return;
  }
  if (tx < stats.tx_min) stats.tx_min = tx;
  if (tx > stats.tx_max) stats.tx_max = tx;
  if (ty < stats.ty_min) stats.ty_min = ty;
  if (ty > stats.ty_max) stats.ty_max = ty;
}

static void stats_max(uint32_t* max, uint32_t start) {
  uint32_t ms = clicker_ms_since(start);
  if (ms > *max) *max = ms;
}

// Call at the start of a frame.
static void stats_frame(void) {
  stats_max(&stats.max_frame, stats.last_frame);
  stats.last_frame = clicker_now();
  stats.frames++;
  uint32_t window = clicker_ms_since(stats.window_start);
  if (window < 1000) return;
  printf("[spark] %lu ms: %d frames, max frame %lu ms, max read %lu ms, max draw %lu ms, %d failed reads; "
         "tilt x %d..%d y %d..%d\n",
         (unsigned long) window, stats.frames, (unsigned long) stats.max_frame, (unsigned long) stats.max_read,
         (unsigned long) stats.max_draw, stats.failed, stats.tx_min, stats.tx_max, stats.ty_min, stats.ty_max);
  stats_reset();
}
#endif

// --- Playfield ---

static int dist2(int ax, int ay, int bx, int by) {
  return (ax - bx) * (ax - bx) + (ay - by) * (ay - by);
}

// A random point (in F) at least `margin` px outside every pit and `ball_gap`
// px from the marble.
static void free_spot(int bx, int by, int margin, int ball_gap, int* out_x, int* out_y) {
  for (int tries = 0; tries < 200; tries++) {
    int x = clicker_random(6, SCREEN_W - 7) * F;
    int y = clicker_random(TOP + 5, SCREEN_H - 6) * F;
    if (dist2(x, y, bx, by) < (ball_gap * F) * (ball_gap * F)) continue;
    bool clear = true;
    for (int i = 0; i < pit_count && clear; i++) {
      int d = (pits[i].r + margin) * F;
      clear = dist2(x, y, pits[i].x, pits[i].y) >= d * d;
    }
    if (clear) {
      *out_x = x;
      *out_y = y;
      return;
    }
  }
  *out_x = SCREEN_W / 2 * F;
  *out_y = (TOP + SCREEN_H) / 2 * F;
}

static void make_pits(int level, int bx, int by) {
  pit_count = 0;
  int want = 2 + level < MAX_PITS ? 2 + level : MAX_PITS;
  for (int n = 0; n < want; n++) {
    for (int tries = 0; tries < 100; tries++) {
      int r = clicker_random(5, 8);
      int x = clicker_random(r + 2, SCREEN_W - r - 3) * F;
      int y = clicker_random(TOP + r + 2, SCREEN_H - r - 3) * F;
      if (dist2(x, y, bx, by) < ((r + 14) * F) * ((r + 14) * F)) continue;
      bool clear = true;
      for (int i = 0; i < pit_count && clear; i++) {
        int d = (r + pits[i].r + 6) * F;
        clear = dist2(x, y, pits[i].x, pits[i].y) >= d * d;
      }
      if (clear) {
        pits[pit_count++] = (pit_t) {x, y, r, 0, 0};
        break;
      }
    }
  }
  if (level >= 3 && pit_count > 0) {
    int sp = (level - 2 < 4 ? level - 2 : 4) * 8;
    pits[0].vx = rand() & 1 ? sp : -sp;
    pits[0].vy = rand() & 1 ? sp : -sp;
  }
}

// A dithered disc with a solid rim.
static void draw_pit(const pit_t* p) {
  int cx = p->x / F, cy = p->y / F, r = p->r;
  u8g2_DrawDisc(u8g2, cx, cy, r, U8G2_DRAW_ALL);
  u8g2_SetDrawColor(u8g2, 0);
  for (int y = -r; y <= r; y++) {
    for (int x = -r; x <= r; x++) {
      if (((x + y) & 1) && x * x + y * y < (r - 1) * (r - 1)) u8g2_DrawPixel(u8g2, cx + x, cy + y);
    }
  }
  u8g2_SetDrawColor(u8g2, 1);
}

// One run; returns the score, or -1 if the player exited.
static int play(axes_t axes, const accel_t* zero) {
  char line[24];
  int level = 1, score = 0, lives = 3;
  int time_left = TIME_START;
  int bx = SCREEN_W / 2 * F, by = (TOP + SCREEN_H) / 2 * F;
  int vx = 0, vy = 0;
  int sx, sy;
  int got = 0;
  int hop = 0, cool = 0, fall = 0, banner = 0;
  int frame = 0;
  bool fire_prev = true;

  make_pits(level, bx, by);
  free_spot(bx, by, 5, 25, &sx, &sy);
#if SPARK_DRIFT_STATS
  stats_reset();
#endif

  while (1) {
    uint32_t t0 = clicker_now();
    if (clicker_presses() & KEY(BTN_LEFT)) {
      if (clicker_confirm_exit()) return -1;
      fire_prev = true;
      continue;
    }
    frame++;
#if SPARK_DRIFT_STATS
    stats_frame();
    uint32_t read_start = clicker_now();
#endif

    accel_t acc = {{0, 0, 0}};
    int tx = 0, ty = 0;
    bool read_ok = accel(&acc);
#if SPARK_DRIFT_STATS
    stats_max(&stats.max_read, read_start);
    stats_tilt(read_ok, (acc.v[axes.a] - zero->v[axes.a]) * axes.s, (acc.v[axes.b] - zero->v[axes.b]) * axes.t);
#endif
    if (read_ok) {
      tx = (acc.v[axes.a] - zero->v[axes.a]) * axes.s;
      ty = (acc.v[axes.b] - zero->v[axes.b]) * axes.t;
      if (abs(tx) < DEADZONE) tx = 0;
      if (abs(ty) < DEADZONE) ty = 0;
    }

    bool fire = clicker_fire_held();
    if (fire && !fire_prev && !cool && !fall) {
      hop  = HOP_FRAMES;
      cool = HOP_COOLDOWN;
    }
    fire_prev = fire;
    if (hop) hop--;
    if (cool) cool--;
    if (banner) banner--;

    // Drifting pits bounce off the walls.
    for (int i = 0; i < pit_count; i++) {
      pit_t* p = &pits[i];
      if (!p->vx && !p->vy) continue;
      p->x += p->vx;
      p->y += p->vy;
      if (p->x < (p->r + 1) * F || p->x > (SCREEN_W - 2 - p->r) * F) p->vx = -p->vx;
      if (p->y < (TOP + p->r + 1) * F || p->y > (SCREEN_H - 2 - p->r) * F) p->vy = -p->vy;
    }

    if (fall) {
      if (--fall == 0) {
        if (--lives == 0) return score;
        free_spot(SCREEN_W / 2 * F, (TOP + SCREEN_H) / 2 * F, 8, 0, &bx, &by);
        vx = vy = 0;
      }
    } else {
      vx = clamp(vx + tdiv(tx, ACC_DIV), -VMAX, VMAX);
      // Lowering the top edge rolls the marble up the screen.
      vy = clamp(vy - tdiv(ty, ACC_DIV), -VMAX, VMAX);
      vx -= tdiv(vx, 32);
      vy -= tdiv(vy, 32);
      bx += vx;
      by += vy;
      if (bx < R * F || bx > (SCREEN_W - 1 - R) * F) {
        bx = clamp(bx, R * F, (SCREEN_W - 1 - R) * F);
        vx = -vx / 2;
      }
      if (by < (TOP + R) * F || by > (SCREEN_H - 1 - R) * F) {
        by = clamp(by, (TOP + R) * F, (SCREEN_H - 1 - R) * F);
        vy = -vy / 2;
      }
      if (!hop) {
        for (int i = 0; i < pit_count; i++) {
          int d = (pits[i].r - 1) * F;
          if (dist2(bx, by, pits[i].x, pits[i].y) < d * d) {
            fall = 20;
            bx   = pits[i].x;
            by   = pits[i].y;
            vx   = vy = 0;
            break;
          }
        }
      }
      if (!fall && dist2(bx, by, sx, sy) < ((R + 3) * F) * ((R + 3) * F)) {
        score    += 10;
        time_left = time_left + TIME_SPARK < TIME_MAX ? time_left + TIME_SPARK : TIME_MAX;
        if (++got == SPARKS_PER_LEVEL) {
          got = 0;
          level++;
          score += 50;
          make_pits(level, bx, by);
          banner = 45;
        }
        free_spot(bx, by, 5, 25, &sx, &sy);
      }
    }

    if (--time_left <= 0) return score;

    // Draw
    u8g2_ClearBuffer(u8g2);
    snprintf(line, sizeof(line), "%d", score);
    u8g2_DrawStr(u8g2, 0, 0, line);
    snprintf(line, sizeof(line), "L%d", level);
    u8g2_DrawStr(u8g2, 52, 0, line);
    for (int i = 0; i < lives; i++) {
      u8g2_DrawDisc(u8g2, SCREEN_W - 4 - 8 * i, 3, 2, U8G2_DRAW_ALL);
    }
    // Hop ready: filled.
    if (cool) {
      u8g2_DrawCircle(u8g2, SCREEN_W - 32, 3, 2, U8G2_DRAW_ALL);
    } else {
      u8g2_DrawDisc(u8g2, SCREEN_W - 32, 3, 2, U8G2_DRAW_ALL);
    }
    u8g2_DrawHLine(u8g2, 0, 8, SCREEN_W * time_left / TIME_MAX);
    for (int i = 0; i < pit_count; i++) {
      draw_pit(&pits[i]);
    }
    int x = sx / F, y = sy / F;
    u8g2_DrawHLine(u8g2, x - 2, y, 5);
    u8g2_DrawVLine(u8g2, x, y - 2, 5);
    if (frame & 4) {
      u8g2_DrawPixel(u8g2, x - 2, y - 2);
      u8g2_DrawPixel(u8g2, x + 2, y - 2);
      u8g2_DrawPixel(u8g2, x - 2, y + 2);
      u8g2_DrawPixel(u8g2, x + 2, y + 2);
    }
    x = bx / F;
    y = by / F;
    if (fall) {
      u8g2_DrawDisc(u8g2, x, y, R * fall / 20, U8G2_DRAW_ALL);
    } else if (hop) {
      // Shadow, and the marble in the air.
      u8g2_DrawCircle(u8g2, x, y, R, U8G2_DRAW_ALL);
      u8g2_DrawDisc(u8g2, x, y - 3, R + 1, U8G2_DRAW_ALL);
      u8g2_SetDrawColor(u8g2, 0);
      u8g2_DrawPixel(u8g2, x - 1, y - 5);
      u8g2_SetDrawColor(u8g2, 1);
    } else {
      u8g2_DrawDisc(u8g2, x, y, R, U8G2_DRAW_ALL);
      u8g2_SetDrawColor(u8g2, 0);
      u8g2_DrawPixel(u8g2, x - 1, y - 1);
      u8g2_SetDrawColor(u8g2, 1);
    }
    if (banner) {
      snprintf(line, sizeof(line), "LEVEL %d", level);
      u8g2_SetDrawColor(u8g2, 0);
      u8g2_DrawBox(u8g2, 32, 27, 64, 14);
      u8g2_SetDrawColor(u8g2, 1);
      u8g2_DrawFrame(u8g2, 32, 27, 64, 14);
      clicker_text_c(line, 30);
    }
#if SPARK_DRIFT_STATS
    uint32_t draw_start = clicker_now();
#endif
    u8g2_SendBuffer(u8g2);
#if SPARK_DRIFT_STATS
    stats_max(&stats.max_draw, draw_start);
#endif
    if (clicker_pace(t0, FRAME_MS)) {
      clicker_resume();
      fire_prev = true;
#if SPARK_DRIFT_STATS
      stats_reset();
#endif
    }
  }
}

static void title_art(int frame) {
  char line[16];
  u8g2_SetFont(u8g2, FONT_TITLE);
  clicker_text_c("Spark Drift", 2);
  u8g2_SetFont(u8g2, FONT_TEXT);
  // Roll back and forth.
  int x = 20 + (frame * 2) % 176;
  if (x >= 108) x = 216 - x;
  u8g2_DrawDisc(u8g2, x, 28, R, U8G2_DRAW_ALL);
  u8g2_SetDrawColor(u8g2, 0);
  u8g2_DrawPixel(u8g2, x - 1, 27);
  u8g2_SetDrawColor(u8g2, 1);
  snprintf(line, sizeof(line), "best %d", best);
  clicker_text_c(line, 38);
}

int main(void) {
  static const char* const hints[] = {"RIGHT/SIDE: start", "DOWN: tilt setup", "LEFT: exit"};
  accel_t probe;

  u8g2 = clicker_init();
  if (u8g2 == NULL) {
    printf("spark_drift: no screen\n");
    return -1;
  }
  if (!libtocksync_ninedof_exists() || !accel(&probe)) {
    printf("spark_drift: no accelerometer\n");
    u8g2_ClearBuffer(u8g2);
    clicker_text_c("IMU not found", 24);
    u8g2_SendBuffer(u8g2);
    return -1;
  }

  // Wait for the menu to show the game before the tilt setup.
  clicker_pace(clicker_now(), 0);
  axes_t axes = setup_axes();
  while (1) {
    int k = clicker_title(title_art, hints, 3, KEYS_FIRE | KEY(BTN_DOWN));
    if (k == BTN_DOWN) {
      axes = setup_axes();
      continue;
    }
    while (1) {
      // However it's held now counts as level.
      accel_t zero;
      if (!avg_accel(&zero, 8)) zero = (accel_t) {{0, 0, G}};
      int score = play(axes, &zero);
      if (score < 0) break;
      clicker_game_over(score, best);
      if (score > best) best = score;
      if (!clicker_fire_held()) break;
      clicker_wait_release();
    }
  }
}
