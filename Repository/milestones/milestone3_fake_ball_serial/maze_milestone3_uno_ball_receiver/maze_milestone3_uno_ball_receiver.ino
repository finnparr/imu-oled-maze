// CMPE 3815 -- 6-OLED rolling-ball maze
// Milestone 3: Uno receives B,x,y,state from Nano and draws ball on maze.
//
// Nano fake sender format:
//   B,ballX,ballY,state\n
// Wiring:
//   Nano TX / Serial1 TX -> Uno D8
//   Nano GND             -> common ground
//   Uno A4/SDA           -> TCA SDA
//   Uno A5/SCL           -> TCA SCL
//
// Physical display lathe usert:
//   [ CH 3 ][ CH 4 ][ CH 5 ]   top row    -- physically upside down (rotation 2)
//   [ CH 0 ][ CH 1 ][ CH 2 ]   bottom row -- upright              (rotation 0)

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/pgmspace.h>

// -------- I2C / serial settings --------
#define TCA_ADDR  0x70
#define OLED_ADDR 0x3C

// Nano TX -> Uno D8. D9 unused, but SoftwareSerial needs a TX pin.
SoftwareSerial nanoSerial(8, 9); // RX, TX

// -------- World / screen geometry --------
#define SCREEN_W      128
#define SCREEN_H       64
#define WORLD_W       384
#define WORLD_H       128
#define NUM_SCREENS     6
#define BALL_R          3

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

// -------- Start / finish --------
const int16_t START_X  =  15;
const int16_t START_Y  = 115;
const int16_t FINISH_X = 355;
const int16_t FINISH_Y =   6;
const int16_t FINISH_W =  22;
const int16_t FINISH_H =  22;

// -------- Ball state received from Nano --------
int16_t ballX = START_X;
int16_t ballY = START_Y;
int16_t oldBallX = START_X;
int16_t oldBallY = START_Y;
uint8_t gameState = 0;
bool haveBall = false;

char lineBuffer[32];
uint8_t lineIndex = 0;

// -------- TCA9548A helpers --------
static void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

static void tcaSelect(uint8_t ch) {
  tcaOff();
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
}

// -------- Free SRAM probe --------
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

// -------- Geometry helpers --------
static bool circleOverlapsScreen(int16_t x, int16_t y, int16_t r, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + r >= ox) && (x - r < ox + SCREEN_W) &&
         (y + r >= oy) && (y - r < oy + SCREEN_H);
}

static bool rectOverlapsScreen(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + w > ox) && (x < ox + SCREEN_W) &&
         (y + h > oy) && (y < oy + SCREEN_H);
}

// -------- Per-screen rendering --------
// Renders the static maze plus the ball if requested and if it overlaps this screen.
void renderScreen(uint8_t logical, bool drawBall) {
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

  // ---- Finish zone ----
  if (rectOverlapsScreen(FINISH_X, FINISH_Y, FINISH_W, FINISH_H, logical)) {
    int16_t lx = FINISH_X - originX;
    int16_t ly = FINISH_Y - originY;
    display.drawRect(lx,     ly,     FINISH_W,     FINISH_H,     SSD1306_WHITE);
    display.drawRect(lx + 2, ly + 2, FINISH_W - 4, FINISH_H - 4, SSD1306_WHITE);
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(lx + 8, ly + 8);
    display.print('F');
  }

  // ---- Start marker ----
  if (circleOverlapsScreen(START_X, START_Y, 4, logical)) {
    int16_t lx = START_X - originX;
    int16_t ly = START_Y - originY;
    display.drawCircle(lx, ly, 4, SSD1306_WHITE);
    display.drawPixel (lx, ly,    SSD1306_WHITE);
  }

  // ---- Ball ----
  if (drawBall && haveBall && circleOverlapsScreen(ballX, ballY, BALL_R, logical)) {
    int16_t lx = ballX - originX;
    int16_t ly = ballY - originY;
    display.fillCircle(lx, ly, BALL_R, SSD1306_WHITE);
    display.drawCircle(lx, ly, BALL_R + 1, SSD1306_WHITE);
  }

  // Optional win marker. Keep it tiny to avoid SRAM use.
  if (gameState == 1 && logical == 2) {
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(70, 54);
    display.print(F("WIN"));
  }

  display.display();
}

void renderAllScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) {
    renderScreen(i, haveBall);
  }
}

// Redraw only screens that contain old ball, new ball, or finish/win state.
void redrawAffectedScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) {
    bool affected = false;

    if (circleOverlapsScreen(oldBallX, oldBallY, BALL_R + 1, i)) affected = true;
    if (circleOverlapsScreen(ballX,    ballY,    BALL_R + 1, i)) affected = true;
    if (gameState == 1 && i == 2) affected = true;

    if (affected) renderScreen(i, haveBall);
  }
}

// -------- One-time per-OLED init --------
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

  // Moderate contrast to save current and reduce weak-channel weirdness.
  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(0x70);

  display.clearDisplay();
  display.display();
}

// -------- Serial parsing --------
void handleLine(char *line) {
  // Expected: B,x,y,state
  if (line[0] != 'B' || line[1] != ',') return;

  char *p = line + 2;
  char *tok;

  tok = strtok(p, ",");
  if (!tok) return;
  int16_t newX = atoi(tok);

  tok = strtok(NULL, ",");
  if (!tok) return;
  int16_t newY = atoi(tok);

  tok = strtok(NULL, ",");
  if (!tok) return;
  uint8_t newState = (uint8_t)atoi(tok);

  // Basic bounds check. Reject garbage lines.
  if (newX < 0 || newX >= WORLD_W || newY < 0 || newY >= WORLD_H) {
    Serial.println(F("Rejected bad ball line"));
    return;
  }

  oldBallX = ballX;
  oldBallY = ballY;
  ballX = newX;
  ballY = newY;
  gameState = newState;
  haveBall = true;

  Serial.print(F("B "));
  Serial.print(ballX);
  Serial.print(',');
  Serial.print(ballY);
  Serial.print(F(" s="));
  Serial.println(gameState);

  redrawAffectedScreens();
}

void readNanoSerial() {
  while (nanoSerial.available()) {
    char c = nanoSerial.read();

    if (c == '\n') {
      lineBuffer[lineIndex] = '\0';
      handleLine(lineBuffer);
      lineIndex = 0;
    } else if (c != '\r') {
      if (lineIndex < sizeof(lineBuffer) - 1) {
        lineBuffer[lineIndex++] = c;
      } else {
        // Overflow protection: reset buffer.
        lineIndex = 0;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  nanoSerial.begin(9600);
  delay(50);

  Serial.println(F("=== CMPE 3815 maze ==="));
  Serial.println(F("M3: serial ball renderer"));

  Wire.begin();
  Wire.setClock(400000);   // Try 400000 later only if wiring stays stable.

  for (uint8_t i = 0; i < NUM_SCREENS; i++) initOneOLED(i);

  // Draw the maze once with the starting ball.
  haveBall = true;
  ballX = START_X;
  ballY = START_Y;
  oldBallX = ballX;
  oldBallY = ballY;
  renderAllScreens();

  Serial.print(F("Walls: "));    Serial.println(NUM_WALLS);
  Serial.print(F("Free RAM: ")); Serial.println(freeRam());
  Serial.println(F("Waiting for Nano messages: B,x,y,state"));
}

void loop() {
  readNanoSerial();
}
