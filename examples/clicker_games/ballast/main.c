// Ballast: load cargo onto a beam balanced on a pivot without tipping it.
//
// Crates 1-4 cells wide fall onto the beam; outlined crates weigh their width,
// solid ones double. The meter at the top shows the balance. Lean too far and
// crates slide off the heavy end (one of 3 lives). A completely filled layer is
// stowed below deck: it disappears and scores 100, double when the beam is
// close to level. Game over when there's no room for the next crate.
//
// The game is played in portrait, with the clicker turned 90 degrees
// counterclockwise; the title screen is the normal way round.

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include <clicker.h>
#include <u8g2.h>

// Portrait screen width.
#define PW 64

// Buttons in portrait: turned counterclockwise, up points left.
#define P_LEFT  BTN_UP
#define P_RIGHT BTN_DOWN
#define P_UP    BTN_RIGHT
#define P_DOWN  BTN_LEFT

#define CELL 4
#define COLS 14
#define ROWS 24
// Field left edge and top.
#define FX 4
#define FY 20
#define BEAM_Y (FY + ROWS * CELL)
#define MID_X (FX + COLS * CELL / 2)
// Torque (weight x half-cells from the pivot) the beam takes before cargo
// slides off.
#define LIMIT 60
#define FRAME_MS 33

#define MAX_CRATES (ROWS * COLS)
#define MAX_SLIDES 16
#define BANNER_FRAMES 40

typedef struct {
  int8_t col, row, w;
  bool heavy;
} crate_t;

// A crate sliding off the beam, in portrait pixels.
typedef struct {
  int x, y, w, dir, age;
  bool heavy;
} slide_t;

static u8g2_t* u8g2;
static int best;

static crate_t crates[MAX_CRATES];
static int crate_count;
static slide_t slides[MAX_SLIDES];
static int slide_count;

static void portrait(bool on) {
  u8g2_SetDisplayRotation(u8g2, on ? U8G2_R1 : U8G2_R0);
}

// --- Cargo ---

static int weight(const crate_t* k) {
  return k->w * (k->heavy ? 2 : 1);
}

static int torque(void) {
  int t = 0;
  for (int i = 0; i < crate_count; i++) {
    t += weight(&crates[i]) * (2 * crates[i].col + crates[i].w - COLS);
  }
  return t;
}

// The row a crate of width `w` at `col` lands in.
static int landing_row(int col, int w) {
  int top = ROWS;
  for (int i = 0; i < crate_count; i++) {
    const crate_t* k = &crates[i];
    if (k->col < col + w && col < k->col + k->w && k->row < top) top = k->row;
  }
  return top - 1;
}

// Would a crate at pixel height y overlap anything?
static bool blocked(int col, int w, int y) {
  if (col < 0 || col + w > COLS) return true;
  int r0 = (y - FY) / CELL;
  int r1 = (y - FY + CELL - 1) / CELL;
  for (int i = 0; i < crate_count; i++) {
    const crate_t* k = &crates[i];
    if ((k->row == r0 || k->row == r1) && k->col < col + w && col < k->col + k->w) return true;
  }
  return false;
}

// Let crates drop into gaps left by removed ones.
static void settle(void) {
  bool moved = true;
  while (moved) {
    moved = false;
    for (int i = 0; i < crate_count; i++) {
      crate_t* k = &crates[i];
      int below  = ROWS;
      for (int j = 0; j < crate_count; j++) {
        const crate_t* o = &crates[j];
        if (j != i && o->row > k->row && o->col < k->col + k->w && k->col < o->col + o->w && o->row < below) {
          below = o->row;
        }
      }
      if (below - 1 > k->row) {
        k->row = below - 1;
        moved  = true;
      }
    }
  }
}

static void remove_crate(int i) {
  crates[i] = crates[--crate_count];
}

static crate_t new_crate(void) {
  static const int8_t widths[] = {1, 2, 2, 3, 3, 4};
  int8_t w = widths[rand() % 6];
  return (crate_t) {(COLS - w) / 2, 0, w, rand() % 4 == 0};
}

static void draw_crate(int x, int y, int w, bool heavy) {
  if (heavy) {
    u8g2_DrawBox(u8g2, x, y, w * CELL - 1, CELL - 1);
  } else {
    u8g2_DrawFrame(u8g2, x, y, w * CELL - 1, CELL - 1);
  }
}

static void draw_banner(const char* text) {
  u8g2_SetDrawColor(u8g2, 0);
  u8g2_DrawBox(u8g2, 0, 50, PW, 13);
  u8g2_SetDrawColor(u8g2, 1);
  u8g2_DrawFrame(u8g2, 0, 50, PW, 13);
  clicker_text_c(text, 52);
}

// After a crate landed: lets crates slide off the heavy end and stows full
// layers. Returns whether any crate slid off.
static bool resolve(int* score, int* cleared, const char** banner, int* banner_t) {
  bool tipped = false;
  while (1) {
    int t = torque();
    if (abs(t) > LIMIT) {
      // The outermost crate on the heavy end, the highest one first.
      int side = t > 0 ? 1 : -1;
      int pick = 0;
      for (int i = 1; i < crate_count; i++) {
        int di = side * (2 * crates[i].col + crates[i].w - COLS);
        int dp = side * (2 * crates[pick].col + crates[pick].w - COLS);
        if (di > dp || (di == dp && crates[i].row < crates[pick].row)) pick = i;
      }
      const crate_t* k = &crates[pick];
      if (slide_count < MAX_SLIDES) {
        slides[slide_count++] = (slide_t) {FX + k->col * CELL, FY + k->row * CELL, k->w, side, 0, k->heavy};
      }
      remove_crate(pick);
      tipped = true;
      settle();
      continue;
    }

    int count[ROWS] = {0};
    bool full[ROWS] = {false};
    int full_count  = 0;
    for (int i = 0; i < crate_count; i++) count[crates[i].row] += crates[i].w;
    for (int r = 0; r < ROWS; r++) {
      if (count[r] == COLS) {
        full[r] = true;
        full_count++;
      }
    }
    if (full_count == 0) break;
    bool level = abs(t) <= LIMIT / 6;
    for (int i = 0; i < crate_count; i++) {
      if (full[crates[i].row]) remove_crate(i--);
    }
    *score   += 100 * full_count * (level ? 2 : 1);
    *cleared += full_count;
    *banner   = level ? "LEVEL x2" : "STOWED";
    *banner_t = BANNER_FRAMES;
    settle();
  }
  return tipped;
}

// One game; returns the score.
static int play(void) {
  char line[24];
  int score = 0, cleared = 0;
  int lives = 3;
  crate_t cur = new_crate();
  crate_t nxt = new_crate();
  // The falling crate's top, in 1/8 px.
  int fy = (FY - CELL) * 8;
  int hold[BTN_COUNT] = {0};
  const char* banner = "";
  int banner_t = 0;

  crate_count = slide_count = 0;
  clicker_presses();

  while (1) {
    uint32_t t0 = clicker_now();
    uint32_t p = clicker_presses();

    // Move, with auto-repeat.
    int y = fy / 8;
    static const int keys[2] = {P_LEFT, P_RIGHT};
    for (int i = 0; i < 2; i++) {
      int key = keys[i], d = i == 0 ? -1 : 1;
      if (clicker_held(key)) {
        int n = ++hold[key];
        if ((n == 1 || (n > 8 && n % 3 == 0)) && !blocked(cur.col + d, cur.w, y)) cur.col += d;
      } else {
        hold[key] = 0;
      }
    }

    int target = FY + landing_row(cur.col, cur.w) * CELL;
    if (p & KEY(P_UP)) {
      fy = target * 8;
    } else {
      int fall = 4 + cleared < 32 ? 4 + cleared : 32;
      fy += clicker_held(P_DOWN) ? 24 : fall;
    }
    if (fy >= target * 8) {
      // Landed
      cur.row = (target - FY) / CELL;
      crates[crate_count++] = cur;
      score += weight(&cur);
      if (resolve(&score, &cleared, &banner, &banner_t)) {
        banner   = "SLIPPED";
        banner_t = BANNER_FRAMES;
        if (--lives == 0) return score;
      }
      cur = nxt;
      nxt = new_crate();
      fy  = (FY - CELL) * 8;
      if (landing_row(cur.col, cur.w) < 0) return score;
    }

    for (int i = 0; i < slide_count; i++) {
      if (++slides[i].age >= 30) slides[i--] = slides[--slide_count];
    }
    if (banner_t) banner_t--;

    // Draw
    u8g2_ClearBuffer(u8g2);
    snprintf(line, sizeof(line), "%d", score);
    u8g2_DrawStr(u8g2, 0, 0, line);
    for (int i = 0; i < lives; i++) {
      u8g2_DrawBox(u8g2, PW - 5 - 6 * i, 1, 4, 5);
    }
    // Balance meter, and the next crate.
    int t = torque();
    u8g2_DrawFrame(u8g2, 0, 11, 39, 6);
    u8g2_DrawVLine(u8g2, 19, 9, 10);
    int mx = 19 + (t * 18 / LIMIT < -18 ? -18 : (t * 18 / LIMIT > 18 ? 18 : t * 18 / LIMIT));
    u8g2_DrawBox(u8g2, mx - 1, 12, 3, 4);
    draw_crate(PW - nxt.w * CELL, 12, nxt.w, nxt.heavy);

    // The right end goes down for a right-heavy load.
    int tilt = t * 4 / LIMIT;
    if (tilt < -4) tilt = -4;
    if (tilt > 4) tilt = 4;
    const int span = COLS * CELL;
    for (int i = 0; i < crate_count; i++) {
      const crate_t* k = &crates[i];
      int cx = FX + k->col * CELL + k->w * CELL / 2;
      draw_crate(FX + k->col * CELL, FY + k->row * CELL + tilt * (2 * (cx - MID_X)) / span, k->w, k->heavy);
    }
    draw_crate(FX + cur.col * CELL, fy / 8, cur.w, cur.heavy);
    for (int i = 0; i < slide_count; i++) {
      const slide_t* s = &slides[i];
      draw_crate(s->x + s->dir * s->age * 2, s->y + s->age * s->age / 6, s->w, s->heavy);
    }
    u8g2_DrawLine(u8g2, FX - 2, BEAM_Y - tilt, FX + span + 1, BEAM_Y + tilt);
    u8g2_DrawLine(u8g2, FX - 2, BEAM_Y + 1 - tilt, FX + span + 1, BEAM_Y + 1 + tilt);
    u8g2_DrawTriangle(u8g2, MID_X, BEAM_Y + 2, MID_X - 6, BEAM_Y + 9, MID_X + 6, BEAM_Y + 9);
    if (banner_t) draw_banner(banner);
    u8g2_SendBuffer(u8g2);
    if (clicker_pace(t0, FRAME_MS)) clicker_resume();
  }
}

// True: play again (up or side), false: back to the title (any other button,
// or after 20 s).
static bool game_over(int score) {
  char line[24];
  clicker_flash();
  u8g2_ClearBuffer(u8g2);
  u8g2_SetFont(u8g2, FONT_TITLE);
  clicker_text_c("GAME", 10);
  clicker_text_c("OVER", 26);
  u8g2_SetFont(u8g2, FONT_TEXT);
  clicker_text_c("score", 50);
  snprintf(line, sizeof(line), "%d", score);
  clicker_text_c(line, 60);
  if (score > best) {
    clicker_text_c("NEW", 78);
    clicker_text_c("BEST!", 88);
  } else {
    clicker_text_c("best", 78);
    snprintf(line, sizeof(line), "%d", best);
    clicker_text_c(line, 88);
  }
  // Right points up in portrait.
  clicker_text_c("RIGHT/SIDE", 104);
  clicker_text_c("again", 114);
  u8g2_SendBuffer(u8g2);

  clicker_delay_ms(1000);
  clicker_wait_release();
  uint32_t start = clicker_now();
  while (clicker_ms_since(start) < 20000) {
    if (clicker_held(P_UP) || clicker_held(BTN_SIDE)) return true;
    if (clicker_any_held()) {
      clicker_wait_release();
      return false;
    }
    if (clicker_pace(clicker_now(), 20)) start = clicker_now();
  }
  return false;
}

static void title_art(int frame) {
  char line[16];
  u8g2_SetFont(u8g2, FONT_TITLE);
  clicker_text_c("Ballast", 2);
  u8g2_SetFont(u8g2, FONT_TEXT);
  // Rocks -3..3.
  int tilt = (frame / 4) % 12;
  tilt = tilt < 6 ? tilt - 3 : 9 - tilt;
  u8g2_DrawLine(u8g2, 34, 30 + tilt, 94, 30 - tilt);
  u8g2_DrawTriangle(u8g2, 64, 31, 58, 38, 70, 38);
  u8g2_DrawBox(u8g2, 38, 25 + tilt, 7, 3);
  u8g2_DrawFrame(u8g2, 80, 25 - tilt, 11, 3);
  snprintf(line, sizeof(line), "best %d", best);
  clicker_text_c(line, 41);
}

int main(void) {
  static const char* const hints[] = {"RIGHT/SIDE: start", "then turn it", "to the LEFT", "LEFT: exit"};

  u8g2 = clicker_init();
  if (u8g2 == NULL) {
    printf("ballast: no screen\n");
    return -1;
  }

  while (1) {
    portrait(false);
    clicker_title(title_art, hints, 4, KEYS_FIRE);
    clicker_wait_release();
    portrait(true);
    while (1) {
      int score  = play();
      bool again = game_over(score);
      if (score > best) best = score;
      if (!again) break;
      clicker_wait_release();
    }
  }
}
