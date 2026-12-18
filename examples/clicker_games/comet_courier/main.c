// Comet Courier: a small side-scrolling dodger for the slide clicker.
//
// Fly a courier ship through a comet field: dodge rocks, pick up data packets
// (+10, refill the blaster), shoot rocks out of the way (+5). The field speeds
// up the longer you survive.

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include <clicker.h>
#include <u8g2.h>

// Sprites, one byte per row, bit 7 is the leftmost pixel.
static const uint8_t SHIP[]   = {0xE0, 0x78, 0xFE, 0xFE, 0x78, 0xE0};
static const uint8_t PACKET[] = {0x20, 0x70, 0xF8, 0x70, 0x20};

// Positions are fixed point, in 1/16 px.
#define F 16
// The playfield starts below the HUD line.
#define TOP 10
#define FRAME_MS 33
#define SHIP_X 6
// Frames per blaster charge.
#define CHARGE_T 60
#define CHARGE_MAX (3 * CHARGE_T)

#define MAX_ROCKS 24
#define MAX_SHOTS 8
#define MAX_BOOMS 8
#define STARS 16

// x/y is the centre, vx the speed to the left.
typedef struct { int x, y, r, vx; } rock_t;
typedef struct { int x, y; } point_t;
typedef struct { int x, y, age; } boom_t;
typedef struct { int x, y, speed; } star_t;

static u8g2_t* u8g2;
static int best;

static rock_t rocks[MAX_ROCKS];
static int rock_count;
static point_t shots[MAX_SHOTS];
static int shot_count;
static boom_t booms[MAX_BOOMS];
static int boom_count;
// Top left; x < 0 when there is none.
static point_t packet;
static star_t stars[STARS];

static int choose(const int* options, int count) {
  return options[rand() % count];
}

static void draw_hud(int score, int charge) {
  char line[24];
  snprintf(line, sizeof(line), "%d", score);
  u8g2_DrawStr(u8g2, 0, 0, line);
  for (int i = 0; i < 3; i++) {
    int x = SCREEN_W - 7 * (3 - i);
    if (charge >= (i + 1) * CHARGE_T) {
      u8g2_DrawBox(u8g2, x, 1, 5, 6);
    } else {
      u8g2_DrawFrame(u8g2, x, 1, 5, 6);
    }
  }
  u8g2_DrawHLine(u8g2, 0, TOP - 2, SCREEN_W);
}

static void draw_world(int sy, int frame) {
  for (int i = 0; i < STARS; i++) {
    u8g2_DrawPixel(u8g2, stars[i].x / F, stars[i].y);
  }
  if (packet.x >= 0) {
    u8g2_DrawBitmap(u8g2, packet.x / F, packet.y / F, 1, 5, PACKET);
  }
  for (int i = 0; i < rock_count; i++) {
    int x = rocks[i].x / F, y = rocks[i].y / F, r = rocks[i].r;
    u8g2_DrawDisc(u8g2, x, y, r, U8G2_DRAW_ALL);
    // Craters.
    u8g2_SetDrawColor(u8g2, 0);
    u8g2_DrawPixel(u8g2, x - r / 2, y - r / 3);
    u8g2_DrawPixel(u8g2, x + r / 3, y + r / 2);
    u8g2_SetDrawColor(u8g2, 1);
  }
  for (int i = 0; i < shot_count; i++) {
    u8g2_DrawHLine(u8g2, shots[i].x / F, shots[i].y, 4);
  }
  for (int i = 0; i < boom_count; i++) {
    u8g2_DrawCircle(u8g2, booms[i].x, booms[i].y, booms[i].age + 2, U8G2_DRAW_ALL);
  }
  int y = sy / F;
  u8g2_DrawBitmap(u8g2, SHIP_X, y, 1, 6, SHIP);
  // Exhaust.
  if (frame & 2) u8g2_DrawVLine(u8g2, SHIP_X - 1, y + 2, 2);
}

// One run; returns the score, or -1 if the player exited.
static int play(void) {
  static const int rock_sizes[] = {3, 4, 4, 5, 6};

  int sy     = 34 * F;
  int charge = CHARGE_MAX;
  int score  = 0;
  int frame  = 0;
  int spawn  = 30;
  // The press that started the game doesn't fire.
  bool fire_prev = true;

  rock_count = shot_count = boom_count = 0;
  packet.x   = -1;
  for (int i = 0; i < STARS; i++) {
    stars[i] = (star_t) {clicker_random(0, SCREEN_W - 1) * F, clicker_random(TOP + 1, SCREEN_H - 1),
                         clicker_random(1, 3)};
  }

  while (1) {
    uint32_t t0 = clicker_now();
    if (clicker_presses() & KEY(BTN_LEFT)) {
      if (clicker_confirm_exit()) return -1;
      fire_prev = true;
      continue;
    }

    // Input
    if (clicker_held(BTN_UP)) sy -= 24;
    if (clicker_held(BTN_DOWN)) sy += 24;
    if (sy < TOP * F) sy = TOP * F;
    if (sy > (SCREEN_H - 6) * F) sy = (SCREEN_H - 6) * F;
    bool fire = clicker_fire_held();
    if (fire && !fire_prev && charge >= CHARGE_T && shot_count < MAX_SHOTS) {
      shots[shot_count++] = (point_t) {(SHIP_X + 8) * F, sy / F + 2};
      charge -= CHARGE_T;
    }
    fire_prev = fire;
    if (charge < CHARGE_MAX) charge++;

    // World: 1 px/frame, +1 every ~21 s, at most 4.
    frame++;
    int speed = F + frame / 40;
    if (speed > 4 * F) speed = 4 * F;
    if (frame % 10 == 0) score++;

    if (--spawn <= 0 && rock_count < MAX_ROCKS) {
      int r = choose(rock_sizes, 5);
      rocks[rock_count++] = (rock_t) {(SCREEN_W + r) * F, clicker_random(TOP + r, SCREEN_H - 1 - r) * F, r,
                                      speed + clicker_random(0, F / 2)};
      spawn = 34 - frame / 90;
      if (spawn < 7) spawn = 7;
      spawn += clicker_random(0, 12);
    }
    if (packet.x < 0 && rand() % 128 == 0) {
      packet = (point_t) {SCREEN_W * F, clicker_random(TOP + 1, SCREEN_H - 6) * F};
    }

    for (int i = 0; i < STARS; i++) {
      stars[i].x -= speed * stars[i].speed / 3;
      if (stars[i].x < 0) {
        stars[i].x += SCREEN_W * F;
        stars[i].y  = clicker_random(TOP + 1, SCREEN_H - 1);
      }
    }
    for (int i = 0; i < rock_count; i++) {
      rocks[i].x -= rocks[i].vx;
      if (rocks[i].x <= -8 * F) rocks[i--] = rocks[--rock_count];
    }
    if (packet.x >= 0) {
      packet.x -= speed;
      if (packet.x <= -6 * F) packet.x = -1;
    }
    for (int i = 0; i < shot_count; i++) {
      shots[i].x += 4 * F;
      if (shots[i].x >= SCREEN_W * F) shots[i--] = shots[--shot_count];
    }
    for (int i = 0; i < boom_count; i++) {
      if (++booms[i].age >= 7) booms[i--] = booms[--boom_count];
    }

    // Collisions
    for (int s = 0; s < shot_count; s++) {
      for (int k = 0; k < rock_count; k++) {
        rock_t* rock = &rocks[k];
        if (abs(shots[s].x + 2 * F - rock->x) < (rock->r + 2) * F &&
            abs(shots[s].y * F - rock->y) < (rock->r + 1) * F) {
          if (boom_count < MAX_BOOMS) booms[boom_count++] = (boom_t) {rock->x / F, rock->y / F, 0};
          rocks[k]   = rocks[--rock_count];
          shots[s--] = shots[--shot_count];
          score     += 5;
          break;
        }
      }
    }
    int cx = (SHIP_X + 4) * F, cy = sy + 3 * F;
    if (packet.x >= 0 && abs(packet.x + 2 * F - cx) < 5 * F && abs(packet.y + 2 * F - cy) < 5 * F) {
      packet.x = -1;
      score   += 10;
      charge   = CHARGE_MAX;
    }
    for (int k = 0; k < rock_count; k++) {
      if (abs(rocks[k].x - cx) < (rocks[k].r + 2) * F && abs(rocks[k].y - cy) < (rocks[k].r + 1) * F) {
        return score;
      }
    }

    // Draw
    u8g2_ClearBuffer(u8g2);
    draw_hud(score, charge);
    draw_world(sy, frame);
    u8g2_SendBuffer(u8g2);
    if (clicker_pace(t0, FRAME_MS)) {
      clicker_resume();
      fire_prev = true;
    }
  }
}

static void title_art(int frame) {
  char line[16];
  u8g2_SetFont(u8g2, FONT_TITLE);
  clicker_text_c("Comet Courier", 2);
  u8g2_SetFont(u8g2, FONT_TEXT);
  u8g2_DrawBitmap(u8g2, 20 + (frame / 2) % 88, 26, 1, 6, SHIP);
  snprintf(line, sizeof(line), "best %d", best);
  clicker_text_c(line, 38);
}

static int title_screen(__attribute__ ((unused)) int best_score) {
  static const char* const hints[] = {"RIGHT/SIDE: start", "LEFT: exit"};
  return clicker_title(title_art, hints, 2, KEYS_FIRE);
}

int main(void) {
  u8g2 = clicker_init();
  if (u8g2 == NULL) {
    printf("comet_courier: no screen\n");
    return -1;
  }
  clicker_play_loop(play, title_screen, &best);
  return 0;
}
