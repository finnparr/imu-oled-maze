// Milestone 6 / V1 polish: Uno six-OLED display controller.
//
// Purpose:
//   This sketch receives game state from the Nano and renders the six-screen
//   maze through a TCA9548A I2C multiplexer. It draws the maze, ball, win
//   overlay, hold-still calibration screen, and time/best-time display.
//
// Hardware role:
//   The Uno is display-only. It does not calculate physics. It receives the
//   Nano's state messages and updates the OLEDs through the multiplexer.
//
// Serial protocol for this version:
//   B,x,y,state,elapsedMs,bestMs

// CMPE 3815 -- 6-OLED rolling-ball maze
// V1 polish: receives B,x,y,state,elapsedMs,bestMs from Nano.
// Adds big win screen, hold-still calibration screen, and run/best timer display.

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/pgmspace.h>

// TCA multiplexer and OLED I2C addresses.
#define TCA_ADDR  0x70
#define OLED_ADDR 0x3C

SoftwareSerial nanoSerial(8, 9); // RX = D8 from Nano TX, TX unused

#define SCREEN_W      128
#define SCREEN_H       64
#define WORLD_W       384
#define WORLD_H       128
#define NUM_SCREENS     6
#define BALL_R          3

Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);

// Logical screen order maps the virtual top row to physical TCA channels 3-5.
const uint8_t screenToChannel[NUM_SCREENS] PROGMEM = { 3, 4, 5, 0, 1, 2 };
const uint8_t screenRotation[NUM_SCREENS] PROGMEM = { 2, 2, 2, 0, 0, 0 };

struct Wall { int16_t x, y, w, h; };

// Maze geometry stored in flash memory to save the Uno's limited SRAM.
const Wall walls[] PROGMEM = {
  {  0,   0, 384,   3},
  {  0, 125, 384,   3},
  {  0,   0,   3, 128},
  {381,   0,   3, 128},

  { 35,  94,   3,  31},
  { 35,  94,  70,   3},
  {104,  75,   3,  22},
  { 72,  72,  36,   3},
  { 12,  82,  28,   3},

  {128, 102,  72,   3},
  {164,  84,   3,  40},
  {200,  84,  48,   3},
  {242,  64,   3,  24},
  {138,  74,  42,   3},
  {220, 104,   3,  20},

  {272,  96,   3,  29},
  {302, 108,  58,   3},
  {350,  76,   3,  33},
  {308,  76,  45,   3},
  {288,  64,   3,  20},
  {260, 116,  32,   3},

  {  3,  30,  70,   3},
  { 73,  30,   3,  30},
  { 28,   3,   3,  22},
  { 44,  48,  54,   3},
  {100,   3,   3,  28},
  { 20,  48,   3,  15},

  {128,  40,  86,   3},
  {170,   3,   3,  32},
  {232,  38,   3,  24},
  {142,  18,  38,   3},
  {200,  18,  42,   3},
  {148,  43,   3,  18},

  {266,  30,  78,   3},
  {314,  30,   3,  34},
  {292,  48,  48,   3},
  {344,   3,   3,  25},
  {260,   3,   3,  22},
  {360,  30,   3,  22},
  {330,  60,  48,   3},
};
const uint8_t NUM_WALLS = sizeof(walls) / sizeof(Wall);

const int16_t START_X  =  15;
const int16_t START_Y  = 115;
const int16_t FINISH_X = 355;
const int16_t FINISH_Y =   6;
const int16_t FINISH_W =  22;
const int16_t FINISH_H =  22;

int16_t ballX = START_X;
int16_t ballY = START_Y;
int16_t oldBallX = START_X;
int16_t oldBallY = START_Y;
uint8_t gameState = 0;
uint8_t oldGameState = 255;
bool haveBall = false;

unsigned long elapsedMs = 0;
unsigned long bestMs = 0;

char lineBuffer[56];
uint8_t lineIndex = 0;

// Disable all TCA channels before selecting a new OLED.
static void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

// Select one TCA channel so the Uno talks to one same-address OLED.
static void tcaSelect(uint8_t ch) {
  tcaOff();
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
}

// Small diagnostic helper used to check remaining Uno SRAM.
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

// Decide whether the ball overlaps a given logical screen region.
static bool circleOverlapsScreen(int16_t x, int16_t y, int16_t r, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + r >= ox) && (x - r < ox + SCREEN_W) &&
         (y + r >= oy) && (y - r < oy + SCREEN_H);
}

// Decide whether a world-coordinate rectangle overlaps one screen.
static bool rectOverlapsScreen(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + w > ox) && (x < ox + SCREEN_W) &&
         (y + h > oy) && (y < oy + SCREEN_H);
}

void printTimeMs(unsigned long ms) {
  unsigned long seconds = ms / 1000;
  unsigned int tenths = (ms % 1000) / 100;
  display.print(seconds);
  display.print('.');
  display.print(tenths);
  display.print('s');
}

// Clip and draw a world-coordinate rectangle onto one selected OLED.
void drawWorldFilledRect(uint8_t logical, int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t originX = (int16_t)col * SCREEN_W;
  int16_t originY = (int16_t)row * SCREEN_H;

  int16_t ix = (x     > originX)            ? x     : originX;
  int16_t iy = (y     > originY)            ? y     : originY;
  int16_t ir = (x + w < originX + SCREEN_W) ? x + w : originX + SCREEN_W;
  int16_t ib = (y + h < originY + SCREEN_H) ? y + h : originY + SCREEN_H;

  if (ir <= ix || ib <= iy) return;

  display.fillRect(ix - originX, iy - originY, ir - ix, ib - iy, color);
}

void drawWorldBoxBorder(uint8_t logical, int16_t x, int16_t y, int16_t w, int16_t h) {
  drawWorldFilledRect(logical, x,     y,     w, 2, SSD1306_WHITE);
  drawWorldFilledRect(logical, x,     y+h-2, w, 2, SSD1306_WHITE);
  drawWorldFilledRect(logical, x,     y,     2, h, SSD1306_WHITE);
  drawWorldFilledRect(logical, x+w-2, y,     2, h, SSD1306_WHITE);
}

// Draw the win message overlay on the current logical screen.
void drawWinOverlay(uint8_t logical) {
  const int16_t boxX = 48;
  const int16_t boxY = 28;
  const int16_t boxW = 288;
  const int16_t boxH = 72;

  drawWorldFilledRect(logical, boxX, boxY, boxW, boxH, SSD1306_BLACK);
  drawWorldBoxBorder(logical, boxX, boxY, boxW, boxH);

  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  if (logical == 1) {          // top-middle screen
    display.setTextSize(3);
    display.setCursor(33, 18);
    display.print(F("YOU"));
  }

  if (logical == 4) {          // bottom-middle screen
    display.setTextSize(2);
    display.setCursor(22, 8);
    display.print(F("WIN!"));

    display.setTextSize(1);
    display.setCursor(14, 34);
    display.print(F("TIME "));
    printTimeMs(elapsedMs);

    display.setCursor(14, 48);
    display.print(F("BEST "));
    if (bestMs == 0) display.print(F("--.-s"));
    else printTimeMs(bestMs);
  }

  if (logical == 5) {          // bottom-right screen
    display.setTextSize(1);
    display.setCursor(16, 24);
    display.print(F("SHAKE"));
    display.setCursor(16, 36);
    display.print(F("TO RESET"));
  }
}

// Draw the hold-still/calibration overlay on the current logical screen.
void drawHoldStillOverlay(uint8_t logical) {
  const int16_t boxX = 48;
  const int16_t boxY = 34;
  const int16_t boxW = 288;
  const int16_t boxH = 60;

  drawWorldFilledRect(logical, boxX, boxY, boxW, boxH, SSD1306_BLACK);
  drawWorldBoxBorder(logical, boxX, boxY, boxW, boxH);

  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  if (logical == 1) {
    display.setTextSize(2);
    display.setCursor(10, 22);
    display.print(F("HOLD"));
    display.setCursor(10, 42);
    display.print(F("STILL"));
  }

  if (logical == 4) {
    display.setTextSize(1);
    display.setCursor(18, 24);
    display.print(F("CALIBRATING"));
    display.setCursor(18, 40);
    display.print(F("NEW RUN"));
  }
}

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

  Wall w;
  for (uint8_t i = 0; i < NUM_WALLS; i++) {
    memcpy_P(&w, &walls[i], sizeof(Wall));

    int16_t ix = (w.x       > originX)            ? w.x       : originX;
    int16_t iy = (w.y       > originY)            ? w.y       : originY;
    int16_t ir = (w.x + w.w < originX + SCREEN_W) ? w.x + w.w : originX + SCREEN_W;
    int16_t ib = (w.y + w.h < originY + SCREEN_H) ? w.y + w.h : originY + SCREEN_H;
    if (ir <= ix || ib <= iy) continue;

    display.fillRect(ix - originX, iy - originY, ir - ix, ib - iy, SSD1306_WHITE);
  }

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

  if (circleOverlapsScreen(START_X, START_Y, 4, logical)) {
    int16_t lx = START_X - originX;
    int16_t ly = START_Y - originY;
    display.drawCircle(lx, ly, 4, SSD1306_WHITE);
    display.drawPixel(lx, ly, SSD1306_WHITE);
  }

  if (drawBall && haveBall && gameState == 0 && circleOverlapsScreen(ballX, ballY, BALL_R, logical)) {
    int16_t lx = ballX - originX;
    int16_t ly = ballY - originY;
    display.fillCircle(lx, ly, BALL_R, SSD1306_WHITE);
    display.drawCircle(lx, ly, BALL_R + 1, SSD1306_WHITE);
  }

  if (gameState == 1) drawWinOverlay(logical);
  if (gameState == 2) drawHoldStillOverlay(logical);

  display.display();
}

void renderAllScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) {
    renderScreen(i, haveBall);
  }
}

// Redraw only screens touched by the old or new ball position to reduce lag.
void redrawAffectedScreens() {
  // Full refresh when state changes to/from win/calibration.
  if (gameState != oldGameState || gameState == 1 || gameState == 2) {
    renderAllScreens();
    oldGameState = gameState;
    return;
  }

  for (uint8_t i = 0; i < NUM_SCREENS; i++) {
    bool affected = false;
    if (circleOverlapsScreen(oldBallX, oldBallY, BALL_R + 1, i)) affected = true;
    if (circleOverlapsScreen(ballX,    ballY,    BALL_R + 1, i)) affected = true;
    if (affected) renderScreen(i, haveBall);
  }
}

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

  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(0x70);

  display.clearDisplay();
  display.display();
}

// Parse one complete Nano serial message.
void handleLine(char *line) {
  // Expected: B,x,y,state,elapsedMs,bestMs
  // Backwards-compatible with old: B,x,y,state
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

  unsigned long newElapsed = elapsedMs;
  unsigned long newBest = bestMs;

  tok = strtok(NULL, ",");
  if (tok) newElapsed = strtoul(tok, NULL, 10);

  tok = strtok(NULL, ",");
  if (tok) newBest = strtoul(tok, NULL, 10);

  if (newX < 0 || newX >= WORLD_W || newY < 0 || newY >= WORLD_H) {
    Serial.println(F("Rejected bad ball line"));
    return;
  }

  oldBallX = ballX;
  oldBallY = ballY;
  ballX = newX;
  ballY = newY;
  gameState = newState;
  elapsedMs = newElapsed;
  bestMs = newBest;
  haveBall = true;

  Serial.print(F("B "));
  Serial.print(ballX);
  Serial.print(',');
  Serial.print(ballY);
  Serial.print(F(" s="));
  Serial.print(gameState);
  Serial.print(F(" t="));
  Serial.print(elapsedMs);
  Serial.print(F(" best="));
  Serial.println(bestMs);

  redrawAffectedScreens();
}

// Accumulate incoming serial characters until a full newline message arrives.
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
  Serial.println(F("V1: win/cal/timer display"));

  Wire.begin();
  Wire.setClock(400000);

  for (uint8_t i = 0; i < NUM_SCREENS; i++) initOneOLED(i);

  haveBall = true;
  ballX = START_X;
  ballY = START_Y;
  oldBallX = ballX;
  oldBallY = ballY;
  gameState = 0;
  oldGameState = 255;
  renderAllScreens();

  Serial.print(F("Walls: "));    Serial.println(NUM_WALLS);
  Serial.print(F("Free RAM: ")); Serial.println(freeRam());
  Serial.println(F("Waiting for Nano messages"));
}

void loop() {
  readNanoSerial();
}
