// CMPE 3815 -- 6-OLED rolling-ball maze
// Milestone 1: Uno-only STATIC maze renderer. No Nano, no ball.
//
// Renders one continuous 384 x 128 maze across six SSD1306 OLEDs
// connected through a TCA9548A I2C multiplexer.
//
// Physical lathe usert (looking at the device, holding it normally):
//   [ CH 3 ][ CH 4 ][ CH 5 ]   top row    -- physically upside down (rotation 2)
//   [ CH 0 ][ CH 1 ][ CH 2 ]   bottom row -- upright              (rotation 0)
//
// Memory notes:
//   * Walls and per-screen tables live in PROGMEM (no SRAM cost).
//   * One Adafruit_SSD1306 object is shared across all six OLEDs.
//     Its 1024-byte buffer is allocated exactly once.
//   * Free RAM is reported in setup() to confirm memory headroom for
//     later milestones (ball, serial input, IMU state on Nano side).

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/pgmspace.h>

// -------- I2C addresses --------
#define TCA_ADDR  0x70
#define OLED_ADDR 0x3C

// -------- World / screen geometry --------
#define SCREEN_W      128
#define SCREEN_H       64
#define WORLD_W       384
#define WORLD_H       128
#define NUM_SCREENS     6

// One shared display object, drawn six times into different OLEDs.
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);

// Logical screen index (0..5) -> TCA channel.
// Logical 0..2 = top row, logical 3..5 = bottom row.
const uint8_t screenToChannel[NUM_SCREENS] PROGMEM = { 3, 4, 5, 0, 1, 2 };

// Logical screen index -> rotation. Top row is mounted upside down.
const uint8_t screenRotation[NUM_SCREENS] PROGMEM = { 2, 2, 2, 0, 0, 0 };

// -------- Maze definition --------
struct Wall { int16_t x, y, w, h; };

// All maze geometry in WORLD coordinates (0..383 x, 0..127 y).
// Revised wall list: 3-pixel wall thickness, wider openings, and no
// full row-seam wall. This avoids accidentally making sections unreachable
// with a ball radius of ~3 pixels while still looking maze-like.
// The physical screen gaps should be treated as visual breaks; gameplay
// crossings should be clear and forgiving.
const Wall walls[] PROGMEM = {
  // ---- Outer border ----
  {  0,   0, 384,   3},
  {  0, 125, 384,   3},
  {  0,   0,   3, 128},
  {381,   0,   3, 128},
  // ---- Bottom-left obstacles ----
  { 35,  94,   3,  31},
  { 35,  94,  70,   3},
  {104,  75,   3,  22},
  { 72,  72,  36,   3},
  { 12,  82,  28,   3},
  // ---- Bottom-middle obstacles ----
  {128, 102,  72,   3},
  {164,  84,   3,  40},
  {200,  84,  48,   3},
  {242,  64,   3,  24},
  {138,  74,  42,   3},
  {220, 104,   3,  20},
  // ---- Bottom-right obstacles ----
  {272,  96,   3,  29},
  {302, 108,  58,   3},
  {350,  76,   3,  33},
  {308,  76,  45,   3},
  {288,  64,   3,  20},
  {260, 116,  32,   3},
  // ---- Top-left obstacles ----
  {  3,  30,  70,   3},
  { 73,  30,   3,  30},
  { 28,   3,   3,  22},
  { 44,  48,  54,   3},
  {100,   3,   3,  28},
  { 20,  48,   3,  15},
  // ---- Top-middle obstacles ----
  {128,  40,  86,   3},
  {170,   3,   3,  32},
  {232,  38,   3,  24},
  {142,  18,  38,   3},
  {200,  18,  42,   3},
  {148,  43,   3,  18},
  // ---- Top-right obstacles ----
  {266,  30,  78,   3},
  {314,  30,   3,  34},
  {292,  48,  48,   3},
  {344,   3,   3,  25},
  {260,   3,   3,  22},
  {360,  30,   3,  22},
  {330,  60,  48,   3},
};
const uint8_t NUM_WALLS = sizeof(walls) / sizeof(Wall);

// -------- Start / finish (drawn for reference; physics in M4) --------
const int16_t START_X  =  15;
const int16_t START_Y  = 115;
const int16_t FINISH_X = 355;
const int16_t FINISH_Y =   6;
const int16_t FINISH_W =  22;
const int16_t FINISH_H =  22;

// -------- TCA9548A helpers --------
static void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

static void tcaSelect(uint8_t ch) {
  tcaOff();                         // avoid two channels live at once
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
}

// -------- Free SRAM probe (handy while bringing the system up) --------
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

// -------- Per-screen rendering --------
//
// We pass UNROTATED, screen-local coordinates to every Adafruit_GFX call.
// setRotation(2) on the top row handles the flip internally, so the
// world-wide lathe usert looks continuous to the player.
void renderScreen(uint8_t logical) {
  uint8_t ch  = pgm_read_byte(&screenToChannel[logical]);
  uint8_t rot = pgm_read_byte(&screenRotation[logical]);

  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t originX = (int16_t)col * SCREEN_W;
  int16_t originY = (int16_t)row * SCREEN_H;

  tcaSelect(ch);
  display.setRotation(rot);
  display.clearDisplay();

  // ---- Walls: clip each one to this screen, then fill ----
  Wall w;
  for (uint8_t i = 0; i < NUM_WALLS; i++) {
    memcpy_P(&w, &walls[i], sizeof(Wall));

    int16_t ix = (w.x       > originX)            ? w.x       : originX;
    int16_t iy = (w.y       > originY)            ? w.y       : originY;
    int16_t ir = (w.x + w.w < originX + SCREEN_W) ? w.x + w.w : originX + SCREEN_W;
    int16_t ib = (w.y + w.h < originY + SCREEN_H) ? w.y + w.h : originY + SCREEN_H;
    if (ir <= ix || ib <= iy) continue;

    display.fillRect(ix - originX, iy - originY,
                     ir - ix,      ib - iy,
                     SSD1306_WHITE);
  }

  // ---- Finish zone: hollow double rectangle with an 'F' in it ----
  {
    int16_t fx0 = FINISH_X,            fy0 = FINISH_Y;
    int16_t fx1 = FINISH_X + FINISH_W, fy1 = FINISH_Y + FINISH_H;
    if (fx1 > originX && fx0 < originX + SCREEN_W &&
        fy1 > originY && fy0 < originY + SCREEN_H) {
      int16_t lx = fx0 - originX;
      int16_t ly = fy0 - originY;
      display.drawRect(lx,     ly,     FINISH_W,     FINISH_H,     SSD1306_WHITE);
      display.drawRect(lx + 2, ly + 2, FINISH_W - 4, FINISH_H - 4, SSD1306_WHITE);
      display.setTextColor(SSD1306_WHITE);
      display.setTextSize(1);
      display.setCursor(lx + 8, ly + 8);
      display.print('F');
    }
  }

  // ---- Start marker: small ring + center pixel ----
  {
    const int16_t r = 4;
    if (START_X + r > originX            && START_X - r < originX + SCREEN_W &&
        START_Y + r > originY            && START_Y - r < originY + SCREEN_H) {
      int16_t lx = START_X - originX;
      int16_t ly = START_Y - originY;
      display.drawCircle(lx, ly, r, SSD1306_WHITE);
      display.drawPixel (lx, ly,    SSD1306_WHITE);
    }
  }

  display.display();
}

// -------- One-time per-OLED init (TCA channel must already be selected) --------
void initOneOLED(uint8_t logical) {
  uint8_t ch = pgm_read_byte(&screenToChannel[logical]);
  tcaSelect(ch);
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.print(F("OLED init FAILED on TCA ch "));
    Serial.println(ch);
  } else {
    Serial.print(F("OLED ok on TCA ch "));
    Serial.println(ch);
  }
  display.clearDisplay();
  display.display();
}

void setup() {
  Serial.begin(9600);
  delay(50);
  Serial.println(F("=== CMPE 3815 maze ==="));
  Serial.println(F("M1: static renderer"));

  Wire.begin();
  Wire.setClock(100000);   // bump to 400000 later once wiring is solid

  for (uint8_t i = 0; i < NUM_SCREENS; i++) initOneOLED(i);
  for (uint8_t i = 0; i < NUM_SCREENS; i++) renderScreen(i);

  Serial.print(F("Walls: "));    Serial.println(NUM_WALLS);
  Serial.print(F("Free RAM: ")); Serial.println(freeRam());
}

void loop() {
  // Static maze: nothing to do. Kept empty intentionally so the sketch can
  // confirm steady output and read the serial diagnostics. Milestone 2
  // adds the ball rendering on top of this same skeleton.
}
