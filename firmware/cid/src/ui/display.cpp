#include "display.h"

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <assert.h>
#include <avr/dtostrf.h>   // dtostrf() is not pulled in by Arduino.h on this core
#include <stdio.h>
#include <string.h>

#include "../board.h"
#include "../errors.h"
#include "../drivers/keypad.h"   // for ui_selfcheck()
#include "../power.h"            // for ui_selfcheck()

namespace ui {
namespace {

// --- Panel + driver ----------------------------------------------------------
// Waveshare 2inch LCD Module, ST7789V, 240x320, hardware SPI on the variant's SPI pins (SCK P0.24 /
// MOSI P0.23; MISO parked on NC P0.16 -- the panel is write-only). CS is tied low in
// the harness (cs=-1, dedicated bus, no CS toggling). RST is ROUTED to PIN_DISP_RST
// (P0.19) but driven FIRMWARE-side (not passed to the ctor) so on() can do a fast
// datasheet-timed HARDWARE reset -- ST7789VW 7.4.5: RESX low >=10 us + ~5 ms settle
// -- robust vs a bad-state power-up (which software SWRESET can't clear), without
// the Adafruit library's ~400 ms default reset delays paid on every gate cycle.
// DC = PIN_DISP_DC (P0.21). The 240x320 panel fills the controller's RAM, so
// init(240,320) sets no offset (Adafruit_ST7789.cpp 1.11.0: colstart = rowstart = 0).
// The module has no level shifter and no LDO: its pins go straight to the
// ST7789V, so off() drives every signal low before the rail drops.
// Pins are board.h symbols.
Adafruit_ST7789 tft(&SPI, /*cs=*/-1, PIN_DISP_DC, /*rst=*/-1);   // RST pulsed in on()

constexpr int16_t W = 240;
constexpr int16_t H = 320;

// SPI clock. 16 MHz keeps the harmonics on the unshielded J5 cable down; the
// locked interface allows 32 MHz or 16 MHz, and a full 240x320 frame takes about
// 77 ms at 16 MHz. The core clamps the request to the SPIM instance's ceiling;
// the bench card checks the achieved SCK.
constexpr uint32_t SPI_HZ = 16000000;
// Portrait. Flip to 2 on the bench if the panel reads upside down for the mount.
constexpr uint8_t ROTATION = 0;
// Rail-power to first-SPI-command settle (before init()). init() then adds ~200
// ms of internal SWRESET+SLPOUT reset delay. Paid on every re-power (each shot).
// Bench-tune: reference/ST7789VW.pdf power-on timing.
constexpr uint32_t SETTLE_MS = 20;
// Gate release to rail off: R28 (10 k) and C35 (100 nF) slow Q1, which
// takes up to 2.7 ms to turn off (main-board/analysis/2026-12-14/power_transients.py).
// delay(n) can return one tick early, hence 4.
constexpr uint32_t OFF_MS = 4;

// --- Colours (RGB565) --------------------------------------------------------
constexpr uint16_t C_BG      = ST77XX_BLACK;
constexpr uint16_t C_TEXT    = ST77XX_WHITE;
constexpr uint16_t C_LABEL   = ST77XX_CYAN;   // labels / units / chrome accents
constexpr uint16_t C_OK      = ST77XX_GREEN;  // shot OK
constexpr uint16_t C_WARN    = ST77XX_RED;    // warning
constexpr uint16_t C_CAUTION = 0xFD20;        // amber -- caution
constexpr uint16_t C_DIM     = 0x7BEF;        // grey -- an invalid / blank readout
constexpr uint16_t C_RULE    = 0x39C7;        // dim grey divider rule

// --- Shot-screen geometry (240x320 portrait) ---------------------------------
// Top status bar, three value rows (DIST/AZ/INC: a label line with the unit at
// its right end, the big number under it), a bottom strip.
constexpr uint8_t VAL_SIZE = 6;               // built-in font scale for the big numbers (leaves the strip 5 size-2 lines)
constexpr uint8_t LBL_SIZE = 2;               // labels + units
constexpr uint8_t BAR_SIZE = 2;               // top status bar text
constexpr int16_t VAL_CH_W = 6 * VAL_SIZE;    // 36 px advance per digit
constexpr int16_t VAL_CH_H = 8 * VAL_SIZE;    // 48 px row advance (glyph 7*size=42)
constexpr uint8_t VAL_COLS = 5;               // fixed field: "359.9" / "-90.0" / "  ---"
constexpr int16_t VAL_LEFT  = 4;
constexpr int16_t VAL_RIGHT = VAL_LEFT + VAL_COLS * VAL_CH_W;   // 184; degree ring right of it
constexpr int16_t DEG_R   = 4;                // degree ring radius
constexpr int16_t DEG_DX  = 8;                // ring centre right of VAL_RIGHT
constexpr int16_t DEG_DY  = 8;                // ring centre below the number top
constexpr int16_t LBL_X   = 4;
constexpr int16_t LBL_H   = 20;               // label line height above the number
constexpr int16_t UNIT_X  = W - 4 - 2 * 6 * LBL_SIZE;           // 2-char unit, right-aligned
constexpr int16_t BAR_H   = 26;               // top status bar height
constexpr int16_t ROW0_Y  = 30;               // DIST label top
constexpr int16_t ROW1_Y  = ROW0_Y + LBL_H + VAL_CH_H;          // 98   AZ
constexpr int16_t ROW2_Y  = ROW1_Y + LBL_H + VAL_CH_H;          // 166  INC
constexpr int16_t STRIP_Y = ROW2_Y + LBL_H + VAL_CH_H + 2;      // 236  top of the bottom strip band
// Word-wrap widths at text size 1, 2 and 3 for a 4-6 px margin each side.
constexpr int COLS_1 = (W - 8) / 6;           // 38
constexpr int COLS_2 = (W - 8) / 12;          // 19
constexpr int COLS_3 = (W - 12) / 18;         // 12

// --- state -------------------------------------------------------------------
enum Screen : uint8_t { SCR_NONE, SCR_SHOT, SCR_MSG, SCR_STATUS, SCR_CHECK };
bool     g_on     = false;
uint16_t g_reinit = 0;         // count of full re-inits (self-test evidence)
Units    g_units  = Units::FEET;
bool     g_blank  = true;      // set by on(): force a full clear on the next screen
Screen   g_screen = SCR_NONE;  // which screen was last painted
uint8_t  g_backlight = 255;    // level the panel returns to on each re-power (setBacklight)

// Presence marker for foundAddress(): SPI has no bus address, so any non-zero
// value once the panel has been initialised is all the self-test needs.
constexpr uint8_t PRESENT_MARK = 0x37;   // nod to "7789"; only != 0 matters

// Drive the backlight to a 0..255 level via PWM on PIN_DISP_BLK. analogWrite()
// takes the first FREE HardwarePWM instance; the buzzer's tone() hard-owns PWM2
// (Tone.cpp), so this lands on a different one -- no contention. 0 = off, 255 =
// full. Used by on()/off() and the display-power policy (setBacklight).
void applyBacklight(uint8_t level) { analogWrite(PIN_DISP_BLK, level); }

// --- boot cave-cricket sprite ------------------------------------------------
// Procedural (zero image assets): a static cave wall drawn once, then a small
// cricket scuttling across the floor band. Drawn straight to the panel with GFX
// primitives; the sprite lives entirely inside the solid floor band so erasing
// the previous frame is a single fill of that band. Off-panel coordinates clip
// in GFX writePixel(), so the cricket entering from the left edge is safe.
constexpr uint16_t C_CAVE    = 0x2124;   // near-black cave rock (background)
constexpr uint16_t C_ROCK    = 0x39C7;   // lighter mottle / stalactites / floor lip
constexpr uint16_t C_GROUND  = 0x4229;   // cave-floor band the cricket walks on
constexpr uint16_t C_CRICK   = 0xCC69;   // warm tan cricket body
constexpr uint16_t C_CRICK_D = 0x7A05;   // darker cricket (head / legs / antennae)

constexpr int16_t  GROUND_Y  = H - 74;   // top of the floor band (sprite lives below it)
constexpr int16_t  CRK_FOOT  = H - 16;   // y of the cricket's feet on the floor
constexpr int16_t  CRK_W     = 42;       // cricket path + erase width
constexpr uint32_t SPRITE_FRAME_MS = 45; // ~22 fps (bench-tune with SPI speed)
constexpr int16_t  SPRITE_STEP_PX  = 3;  // pixels advanced per frame

uint32_t g_bootStartMs   = 0;
bool     g_bootActive    = false;
int32_t  g_bootLastFrame = -1;
int16_t  g_bootPrevX     = -1000;

// Cricket left-edge x at a frame index: enters from -CRK_W, walks right, wraps
// once it fully exits, so any boot duration reads as a continuous scuttle. Pure
// (layout_selfcheck asserts it).
int16_t bootCricketX(int32_t frame) {
  const int32_t span = (int32_t)W + CRK_W;          // enters at -CRK_W, exits past W
  int32_t d = ((int32_t)SPRITE_STEP_PX * frame) % span;
  return (int16_t)(-CRK_W + d);
}

// Paint the static cave wall (once, in bootSpriteStart).
void drawCaveScene() {
  tft.fillScreen(C_CAVE);
  static const int16_t sx[5] = { 94, 306, 535, 759, 935 };  // stalactite x, per mille of W
  static const int16_t sh[5] = { 44, 28, 58, 24, 40 };      // stalactite length
  for (uint8_t i = 0; i < 5; i++) {
    const int16_t x = (int16_t)((int32_t)W * sx[i] / 1000);
    tft.fillTriangle(x - 8, 0, x + 8, 0, x, sh[i], C_ROCK);
  }
  uint32_t s = 0x0C1D5EEDu;                          // deterministic wall mottle (LCG)
  for (uint8_t i = 0; i < 24; i++) {
    s = s * 1664525u + 1013904223u;                  // Numerical Recipes LCG
    int16_t x = (int16_t)((s >> 16) % (uint32_t)W);
    int16_t y = 44 + (int16_t)((s >> 8) % (uint32_t)(GROUND_Y - 56));
    int16_t r = 2 + (int16_t)((s >> 4) % 4u);
    tft.fillCircle(x, y, r, C_ROCK);
  }
  tft.fillRect(0, GROUND_Y, W, H - GROUND_Y, C_GROUND);
  tft.drawFastHLine(0, GROUND_Y, W, C_ROCK);          // floor lip
}

// One cricket at left-edge x with a 2-phase gait (leg/antenna sway).
void drawCricket(int16_t x, uint8_t phase) {
  const int16_t cy = CRK_FOOT - 13;                   // body centre line
  const int8_t  p  = phase ? 3 : -3;                  // gait sway
  tft.drawLine(x + 12, cy + 4, x + 6  + p, CRK_FOOT, C_CRICK_D);   // front legs
  tft.drawLine(x + 18, cy + 5, x + 16 - p, CRK_FOOT, C_CRICK_D);   // middle legs
  tft.drawLine(x + 26, cy + 3, x + 34,     cy + 10,   C_CRICK_D);  // hind femur
  tft.drawLine(x + 34, cy + 10, x + 30 + p, CRK_FOOT, C_CRICK_D);  // hind tibia
  tft.fillCircle(x + 26, cy - 1, 8, C_CRICK);         // humped abdomen
  tft.fillCircle(x + 18, cy + 1, 6, C_CRICK);         // thorax
  tft.fillCircle(x + 10, cy + 2, 4, C_CRICK_D);       // head
  tft.drawLine(x + 8, cy,     x - 6, cy - 9 + (phase ? 2 : -2), C_CRICK_D);  // antennae
  tft.drawLine(x + 8, cy + 2, x - 6, cy + 7 - (phase ? 2 : -2), C_CRICK_D);
}

// Right-justify src into a width-`width` field (leading spaces). Longer strings
// (implausible >=1000 distances) are copied verbatim.
void rjust(char* out, size_t width, const char* s) {
  size_t n = strlen(s);
  if (n >= width) { strcpy(out, s); return; }
  size_t pad = width - n;
  memset(out, ' ', pad);
  strcpy(out + pad, s);
}

void formatBattery(char* out, size_t n, float volts, int pct) {
  char vb[8];
  dtostrf(volts, 0, 1, vb);                        // avoid float in *printf
  if (pct >= 0) snprintf(out, n, "%sV %d%%", vb, pct);
  else          snprintf(out, n, "%sV", vb);
}

uint16_t colourForHealth(const ShotView& v) {
  if (!v.valid) return C_DIM;
  switch (v.health) {
    case Health::CAUTION: return C_CAUTION;
    case Health::WARN:    return C_WARN;
    case Health::OK:      default: return C_OK;
  }
}

// Full clear + chrome reset when the screen kind changes or the panel was just
// re-initialised. showShot passes force=false so its steady periodic redraw
// (opaque, fixed-width fields) never flickers; the event-driven screens pass
// force=true and repaint fully.
void beginScreen(Screen s, bool force) {
  if (force || g_blank || g_screen != s) {
    tft.fillScreen(C_BG);
    g_blank = false;
  }
  g_screen = s;
}

// Word-wrap `text` (optional 1-char severity marker) at `size`/`color`, from
// (x0,y0), wrapping at `maxCols` columns; advance 8*size per line, clipping at
// the panel bottom. Returns the next free y. draw=false only measures: it returns
// the same y and paints nothing (the callers pick a text size that fits).
int drawWrapped(int x0, int y, int maxCols, uint8_t size, uint16_t color,
                char marker, const char* text, bool draw = true) {
  const int lh = 8 * size;
  const int base = marker ? 2 : 0;
  if (draw) {
    tft.setTextSize(size);
    tft.setTextColor(color, C_BG);
  }
  char line[64];                                    // maxCols kept <= COLS_1
  int li = 0, col = 0;
  if (marker) { line[li++] = marker; line[li++] = ' '; col = 2; }
  const char* p = text ? text : "";
  while (*p) {
    while (*p == ' ') p++;                          // skip inter-word spaces
    const char* we = p;
    while (*we && *we != ' ') we++;
    int wl = (int)(we - p);
    if (wl == 0) break;
    if (col > base && col + 1 + wl > maxCols) {      // wrap
      line[li] = 0;
      if (draw && y + lh <= H) { tft.setCursor(x0, y); tft.print(line); }
      y += lh;
      li = 0; col = base;
      if (marker) { line[li++] = ' '; line[li++] = ' '; }   // continuation indent
    }
    if (col > base) { line[li++] = ' '; col++; }     // gap before the word
    for (const char* c = p; c < we; c++) {
      if (col >= maxCols) break;                     // hard-clip an over-long word
      line[li++] = *c; col++;
    }
    p = we;
  }
  if (col > base) {                                  // flush the final line
    line[li] = 0;
    if (draw && y + lh <= H) { tft.setCursor(x0, y); tft.print(line); }
    y += lh;
  }
  return y;
}

// --- shot-screen pieces ------------------------------------------------------
void drawTopBar(const char* ble, const char* batt) {
  constexpr int CW = 6 * BAR_SIZE;                   // character advance
  tft.fillRect(0, 0, W, BAR_H, C_BG);                // widths vary -> clear the band
  tft.setTextSize(BAR_SIZE);
  int bw = 0;                                        // battery text width, right-aligned
  if (batt && batt[0]) {
    bw = (int)strlen(batt) * CW;
    if (bw > W - 8) bw = W - 8;
    tft.setTextColor(C_TEXT, C_BG);
    tft.setCursor(W - 4 - bw, 5);
    tft.print(batt);
  }
  if (ble && ble[0]) {                               // BLE state, clipped short of the battery text
    char b[24];
    int n = (W - 8 - bw - CW) / CW;
    if (n > (int)sizeof(b) - 1) n = (int)sizeof(b) - 1;
    if (n > 0) {
      strncpy(b, ble, (size_t)n); b[n] = 0;
      tft.setTextColor(C_LABEL, C_BG);
      tft.setCursor(4, 5);
      tft.print(b);
    }
  }
  tft.drawFastHLine(0, BAR_H - 1, W, C_RULE);
}

void drawValueRow(int16_t rowY, const char* label, const char* val5,
                  const char* unit, bool degree, uint16_t vcolor) {
  tft.setTextSize(LBL_SIZE);
  tft.setTextColor(C_LABEL, C_BG);
  tft.setCursor(LBL_X, rowY);
  tft.print(label);
  if (unit) {
    tft.setCursor(UNIT_X, rowY);
    tft.print(unit);
  }
  const int16_t valY = rowY + LBL_H;
  tft.setTextSize(VAL_SIZE);                         // fixed-width opaque field -> no flicker
  tft.setTextColor(vcolor, C_BG);
  tft.setCursor(VAL_LEFT, valY);
  tft.print(val5);
  if (degree) tft.drawCircle(VAL_RIGHT + DEG_DX, valY + DEG_DY, DEG_R, C_LABEL);  // degree ring
}

// Bottom strip: a warning owns it (amber caution / red warn), at text size 2
// when it fits the strip and size 1 when it does not; otherwise the active
// distance reference, made loud (amber) when a spike is fitted.
void drawStrip(const ShotView& v) {
  tft.fillRect(0, STRIP_Y - 2, W, H - (STRIP_Y - 2), C_BG);
  tft.drawFastHLine(0, STRIP_Y - 2, W, C_RULE);
  if (v.warning && v.warning[0]) {
    uint16_t c = (v.health == Health::WARN) ? C_WARN : C_CAUTION;
    if (drawWrapped(4, STRIP_Y + 2, COLS_2, 2, c, 0, v.warning, false) <= H)
      drawWrapped(4, STRIP_Y + 2, COLS_2, 2, c, 0, v.warning);
    else
      drawWrapped(4, STRIP_Y + 2, COLS_1, 1, c, 0, v.warning);
    return;
  }
  if (v.reference && v.reference[0]) {
    // A spike is the dangerous non-default (a constant per-leg error if wrong),
    // so paint it amber; the flat back (default) is a quiet cyan confirmation.
    bool spike = strncmp(v.reference, "flat", 4) != 0;
    tft.setTextSize(2);
    tft.setTextColor(spike ? C_CAUTION : C_LABEL, C_BG);
    tft.setCursor(4, STRIP_Y + 2);
    tft.print("REF ");
    tft.print(v.reference);
  }
}

// Layout geometry check -- pure arithmetic, no hardware.
// The fixed shot-screen geometry is checked by the compiler: a layout that does not fit does not build.
static_assert((VAL_LEFT >= 0) && (VAL_RIGHT + DEG_DX + DEG_R < W), "number + degree ring must fit the width");
static_assert(UNIT_X >= LBL_X + 4 * 6 * LBL_SIZE + 6, "unit must clear the 4-char DIST label");
static_assert((5 + 8 * BAR_SIZE < BAR_H - 1) && (BAR_H < ROW0_Y), "bar text above its rule; bar clears row 0");
static_assert(ROW0_Y + LBL_H + VAL_CH_H <= ROW1_Y, "rows 0 and 1 overlap");
static_assert(ROW1_Y + LBL_H + VAL_CH_H <= ROW2_Y, "rows 1 and 2 overlap");
static_assert(ROW2_Y + LBL_H + VAL_CH_H <= STRIP_Y, "row 2 overlaps the bottom strip");
static_assert(STRIP_Y + 2 + 5 * 16 <= H, "the strip must hold 5 lines of size-2 text (the longest shot warning)");
static_assert((4 + COLS_1 * 6 <= W) && (6 + COLS_2 * 12 <= W) && (6 + COLS_3 * 18 <= W), "wrapped text leaves the panel");
static_assert(COLS_1 < 64 - 2, "drawWrapped's line buffer must hold a full size-1 line");
static_assert((CRK_FOOT < H) && (GROUND_Y < CRK_FOOT - 22), "cricket must fit in the floor band");

bool layout_selfcheck() {
  bool ok = true;
  // Boot cricket path: enters off-left, and every frame stays in [-CRK_W, W).
  ok &= (bootCricketX(0) == -CRK_W);
  for (int32_t fr = 0; fr < 4096; fr += 97) {
    int16_t bx = bootCricketX(fr);
    ok &= (bx >= -CRK_W) && (bx < W);
  }
  assert(ok);
  return ok;
}

}  // namespace

// ---------------------------------------------------------------------------
bool begin() {
  pinMode(PIN_DISP_EN, OUTPUT);
  digitalWrite(PIN_DISP_EN, HIGH);      // active-LOW gate: HIGH = rail OFF
  pinMode(PIN_DISP_BLK, OUTPUT);
  digitalWrite(PIN_DISP_BLK, LOW);      // backlight off until on() lights it
  pinMode(PIN_DISP_RST, OUTPUT);
  digitalWrite(PIN_DISP_RST, LOW);      // hold panel in reset until on() (no back-power while rail OFF)
  g_on = false; g_reinit = 0; g_blank = true; g_screen = SCR_NONE;

  on();                                 // power the rail + full init + backlight
  tft.fillScreen(C_BG);                 // start on a clean black panel
  // The SPI bus is write-only (no MISO / RST / CS read-back), so a dead panel
  // cannot be detected in firmware -- init is assumed good once run. The bench
  // card is the real proof-of-life; the self-test just reports the ready line.
  return isOn();
}

void on() {
  if (g_on) return;                     // idempotent
  digitalWrite(PIN_DISP_EN, LOW);       // power the rail (active-LOW P-FET)
  delay(SETTLE_MS);                     // let the rail settle before the first command

  // Hardware reset (RESX): the panel powered up with RST asserted (LOW). Release it
  // per ST7789VW 7.4.5 -- RESX low >=10 us (TRW), then ~5 ms (TRT) before commands.
  digitalWrite(PIN_DISP_RST, LOW);  delayMicroseconds(50);
  digitalWrite(PIN_DISP_RST, HIGH); delay(6);

  // Full re-init: the ST7789 loses ALL state on every power cycle, so this is
  // mandatory, not an optimisation (locked interface: full re-init each gate
  // cycle). init() runs SWRESET + SLPOUT + colour-mode + DISPON with its own
  // internal delays (~200 ms total).
  tft.init(W, H);                       // full ST7789 init, 240x320 (no window offset)
  tft.setSPISpeed(SPI_HZ);
  tft.setRotation(ROTATION);
  tft.fillScreen(C_BG);
  applyBacklight(g_backlight);          // backlight to the current policy level (full unless dimmed)
  g_reinit++;
  g_blank = true;                       // next show* repaints all chrome
  g_on = true;
}

void off() {
  applyBacklight(0);                    // backlight off first (PWM duty 0 holds BLK low)
  // The module has no level shifter: every signal pin goes straight to the ST7789V, so
  // a pin left HIGH would back-feed the unpowered panel through its input ESD clamps
  // for the whole gated magnetic-read window. Adafruit leaves DC HIGH (data mode) and
  // MOSI holding the last bit; SCK idles with the SPI peripheral; RST is HIGH while the
  // panel runs. Drive all four low, then cut power. (on() re-runs tft.init() ->
  // SPI.begin(), which reclaims SCK and MOSI, and pulses RST itself.)
  digitalWrite(PIN_DISP_DC, LOW);       // DC is a GPIO Adafruit leaves HIGH
  pinMode(PIN_DISP_MOSI, OUTPUT);       // reclaim MOSI from the idle SPI peripheral...
  digitalWrite(PIN_DISP_MOSI, LOW);     // ...and hold it low
  pinMode(PIN_DISP_SCK, OUTPUT);        // same for SCK
  digitalWrite(PIN_DISP_SCK, LOW);
  digitalWrite(PIN_DISP_RST, LOW);      // assert reset before the rail drops
  digitalWrite(PIN_DISP_EN, HIGH);      // release the gate -> rail unpowered
  delay(OFF_MS);                        // Q1 is off when off() returns (magnetic quiet)
  g_on = false;
}

bool isOn() { return g_on; }

uint8_t foundAddress() { return g_reinit ? PRESENT_MARK : 0; }

const char* addressStatus() {
  return g_reinit ? "Display ready (ST7789V, 240x320 SPI)."
                  : "Display not initialised.";
}

uint16_t reinitCount() { return g_reinit; }

void setUnits(Units u) { g_units = u; }
Units units() { return g_units; }

void setBacklight(uint8_t level) {
  g_backlight = level;               // remembered for the next re-power (on())
  if (g_on) applyBacklight(level);   // apply now if the panel is up
}

// ---------------------------------------------------------------------------
void showShot(const ShotView& v) {
  if (!g_on) return;
  beginScreen(SCR_SHOT, false);         // conditional clear -> flicker-free periodic redraw
  const uint16_t vc = colourForHealth(v);
  char t[12], buf[8];

  // DIST -- convert metres to the display unit.
  if (v.valid) {
    float d = (g_units == Units::FEET) ? v.distance_m * 3.28084f : v.distance_m;
    dtostrf(d, 0, 1, t); rjust(buf, VAL_COLS, t);
  } else {
    rjust(buf, VAL_COLS, "---");
  }
  // Unit padded to 2 cols ("m ") so the opaque in-place redraw erases the wider
  // "ft" when the surveyor toggles metres <-> feet (no full clear on that path).
  drawValueRow(ROW0_Y, "DIST", buf, (g_units == Units::FEET) ? "ft" : "m ", false, vc);

  // AZ -- 0..360.0 degrees.
  if (v.valid) { dtostrf(v.azimuth_deg, 0, 1, t); rjust(buf, VAL_COLS, t); }
  else         rjust(buf, VAL_COLS, "---");
  drawValueRow(ROW1_Y, "AZ", buf, nullptr, true, vc);

  // INC -- signed; explicit '+' marks an upward sight.
  if (v.valid) {
    if (v.inclination_deg >= 0.0f) { t[0] = '+'; dtostrf(v.inclination_deg, 0, 1, t + 1); }
    else                             dtostrf(v.inclination_deg, 0, 1, t);   // dtostrf adds '-'
    rjust(buf, VAL_COLS, t);
  } else {
    rjust(buf, VAL_COLS, "---");
  }
  drawValueRow(ROW2_Y, "INC", buf, nullptr, true, vc);

  // Status: top bar (BLE + battery), bottom strip (warning or reference).
  char batt[16];
  formatBattery(batt, sizeof(batt), v.battery_volts, v.battery_pct);
  drawTopBar(v.ble, batt);
  drawStrip(v);
}

void showMessages() {
  if (!g_on) return;
  beginScreen(SCR_MSG, true);
  int y = 4;
  uint8_t n = err::count();
  for (int i = (int)n - 1; i >= 0 && y + 16 <= H; i--) {  // newest first
    const err::Entry& e = err::at((uint8_t)i);
    char marker; uint16_t color;
    if (e.severity == err::Severity::FAULT)      { marker = '!'; color = C_WARN; }
    else if (e.severity == err::Severity::WARN)  { marker = '*'; color = C_CAUTION; }
    else                                          { marker = ' '; color = C_TEXT; }
    y = drawWrapped(4, y, COLS_2, 2, color, marker, e.message);
  }
  if (n == 0) {
    tft.setTextSize(2);
    tft.setTextColor(C_TEXT, C_BG);
    tft.setCursor(4, 4);
    tft.print("No messages.");
  }
}

void showStatus(const char* battery, const char* ble, const char* warning) {
  if (!g_on) return;
  beginScreen(SCR_STATUS, true);
  if (warning && warning[0]) {                         // a prompt owns the screen
    drawWrapped(6, H / 2 - 36, COLS_3, 3, C_CAUTION, 0, warning);
    return;
  }
  if (ble && ble[0]) {
    tft.setTextSize(3); tft.setTextColor(C_LABEL, C_BG);
    tft.setCursor(6, H / 2 - 40); tft.print(ble);
  }
  if (battery && battery[0]) {
    tft.setTextSize(3); tft.setTextColor(C_TEXT, C_BG);
    tft.setCursor(6, H / 2); tft.print(battery);
  }
}

void showChecklist(const char* header, const char* const* lines, uint8_t nLines,
                   int percent) {
  if (!g_on) return;
  beginScreen(SCR_CHECK, true);
  int y = 4;
  if (header && header[0]) {
    y = drawWrapped(4, y, COLS_2, 2, C_LABEL, 0, header);  // header / verdict (size 2, cyan)
    tft.drawFastHLine(0, y, W, C_RULE);
    y += 4;
  }
  // Size-2 rows when every line fits above the bottom; size 1 for a report that would not.
  const int  bottom = (percent >= 0) ? (H - 14) : H;   // reserve the foot for the bar
  int fitY = y;
  for (uint8_t i = 0; i < nLines; i++)
    fitY = drawWrapped(4, fitY, COLS_2, 2, C_TEXT, 0, lines[i] ? lines[i] : "", false);
  const uint8_t sz  = (fitY <= bottom) ? 2 : 1;
  const int     col = (sz == 1) ? COLS_1 : COLS_2;
  for (uint8_t i = 0; i < nLines && y + 8 * sz <= bottom; i++) {
    const char* ln = lines[i] ? lines[i] : "";
    uint16_t c = (ln[0] == '>') ? C_OK : C_TEXT;       // highlight a selected menu row
    y = drawWrapped(4, y, col, sz, c, 0, ln);
  }
  if (percent >= 0) {
    if (percent > 100) percent = 100;
    tft.drawRect(4, H - 12, W - 8, 10, C_LABEL);        // progress bar frame
    int w = ((W - 12) * percent) / 100;
    if (w > 0) tft.fillRect(6, H - 10, w, 6, C_OK);
  }
}

// --- boot cave-cricket sprite (see the anonymous-namespace helpers above) -----
void bootSpriteStart() {
  if (!g_on) return;
  drawCaveScene();
  g_bootStartMs   = millis();
  g_bootActive    = true;
  g_bootLastFrame = -1;
  g_bootPrevX     = -1000;
  bootSpriteTick();                    // paint frame 0 straight away
}

void bootSpriteTick() {
  if (!g_on || !g_bootActive) return;
  int32_t frame = (int32_t)((millis() - g_bootStartMs) / SPRITE_FRAME_MS);
  if (frame == g_bootLastFrame) return;               // rate-limit: nothing new yet
  g_bootLastFrame = frame;
  int16_t x = bootCricketX(frame);
  if (g_bootPrevX > -1000)                            // erase the previous cricket
    tft.fillRect(g_bootPrevX - 8, GROUND_Y + 1, CRK_W + 16, H - (GROUND_Y + 1), C_GROUND);
  drawCricket(x, (uint8_t)(frame & 1));
  g_bootPrevX = x;
}

}  // namespace ui

// ---------------------------------------------------------------------------
// Aggregate pure-logic self-check for TEST mode. No hardware touched.
bool ui_selfcheck() {
  bool ok = true;
  ok &= keypad::keypad_selfcheck();
  ok &= power::power_selfcheck();
  ok &= ui::layout_selfcheck();
  return ok;
}
