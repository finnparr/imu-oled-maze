/*
  Uno Final Code -- Six-OLED Maze Display Controller

  Role of this board:
  - Receives compact serial messages from the Nano.
  - Uses a TCA9548A I2C multiplexer to control six same-address OLEDs.
  - Renders a 384x128 virtual maze across six 128x64 SSD1306 displays.
  - Draws the moving ball, win screen, calibration screen, start marker, and finish zone.

  Serial protocol received from Nano:
    B,x,y              normal gameplay ball position
    W,elapsedMs,bestMs win event with run time and best time
    C                  calibration/hold-still event
    R                  reset event; redraw normal maze

  Wiring:
    Nano TX / Serial1 TX -> Uno D8
    Uno A4/SDA -> TCA SDA
    Uno A5/SCL -> TCA SCL
    Common ground between Nano, Uno, TCA, display power, and OLEDs.
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/pgmspace.h>

// I2C addresses: TCA multiplexer and SSD1306 OLEDs.
#define TCA_ADDR  0x70
#define OLED_ADDR 0x3C

// One-way serial link from Nano to Uno. D9 is unused but required by SoftwareSerial.
SoftwareSerial nanoSerial(8, 9); // RX = D8 from Nano TX, TX unused

// Display and world dimensions. Six OLEDs create one 384x128 virtual playfield.
#define SCREEN_W      128
#define SCREEN_H       64
#define WORLD_W       384
#define WORLD_H       128
#define NUM_SCREENS     6
#define BALL_R          3

// One shared SSD1306 display buffer is reused for all six OLEDs to save Uno SRAM.
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);

// Logical screen order is top row then bottom row. Values map each logical screen to a TCA channel.
const uint8_t screenToChannel[NUM_SCREENS] PROGMEM = { 3, 4, 5, 0, 1, 2 };
// Top row is physically upside down, so those screens are rotated 180 degrees in software.
const uint8_t screenRotation[NUM_SCREENS] PROGMEM = { 2, 2, 2, 0, 0, 0 };

// One rectangular maze wall. Stored in program memory to preserve the Uno's limited SRAM.
struct Wall { int16_t x, y, w, h; };

// Maze geometry in world coordinates. The Nano has the same list for collision detection.
const Wall walls[] PROGMEM = {
  // ---- Outer border ----
  {  0,   0, 384,   3},
  {  0, 125, 384,   3},
  {  0,   0,   3, 128},
  {381,   0,   3, 128},

  // ---- Vertical maze walls ----
  { 48,  18,   3,  90},
  { 96,   3,   3,  60},
  { 96,  81,   3,  44},
  {144,  18,   3,  54},
  {144,  90,   3,  35},
  {192,   3,   3,  36},
  {192,  57,   3,  51},
  {240,  18,   3,  42},
  {240,  78,   3,  47},
  {288,   3,   3,  54},
  {288,  75,   3,  50},
  {336,  42,   3,  30},
  {336,  90,   3,  35},

  // ---- Horizontal maze walls ----
  { 18,  24,  54,   3},
  {114,  24,  42,   3},
  {204,  24,  42,   3},
  {258,  24,  42,   3},

  { 18,  48,  66,   3},
  {108,  48,  66,   3},
  {198,  48,  66,   3},
  {306,  48,  42,   3},

  { 18,  72,  54,   3},
  { 90,  72,  66,   3},
  {180,  72,  66,   3},
  {270,  72,  54,   3},

  { 54,  96,  54,   3},
  {144,  96,  54,   3},
  {234,  96,  66,   3},
  {324,  96,  39,   3},

  // ---- Short stubs / dead-end features ----
  { 66,  96,   3,  18},
  {120, 102,  24,   3},
  {168,  18,  24,   3},
  {216, 102,  24,   3},
  {264,  18,  24,   3},
  {312, 102,  24,   3},
  { 24, 108,  24,   3},
  {348,  30,  24,   3}
};
const uint8_t NUM_WALLS = sizeof(walls) / sizeof(Wall);

const int16_t START_X  =  15;
const int16_t START_Y  = 115;
const int16_t FINISH_X = 355;
const int16_t FINISH_Y =   6;
const int16_t FINISH_W =  22;
const int16_t FINISH_H =  22;

// Ball position from the latest Nano message, plus previous position for redraw optimization.
int16_t ballX = START_X;
int16_t ballY = START_Y;
int16_t oldBallX = START_X;
int16_t oldBallY = START_Y;
uint8_t gameState = 0;
uint8_t oldGameState = 255;
bool haveBall = false;

// Run timing values displayed on the win screen.
unsigned long elapsedMs = 0;
unsigned long bestMs = 0;

// Serial line buffer for newline-terminated event messages from the Nano.
char lineBuffer[56];
uint8_t lineIndex = 0;

// Turns off all TCA channels before selecting a specific display.
static void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

// Selects one TCA channel so the Uno can talk to one OLED at address 0x3C.
static void tcaSelect(uint8_t ch) {
  tcaOff();
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
}

// Debug helper used to check remaining Uno SRAM during development.
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

// Tests whether a circle overlaps a logical screen region.
 // This lets the ball be drawn on both screens when crossing a seam.
static bool circleOverlapsScreen(int16_t x, int16_t y, int16_t r, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + r >= ox) && (x - r < ox + SCREEN_W) &&
         (y + r >= oy) && (y - r < oy + SCREEN_H);
}

// Tests whether a rectangle overlaps a logical screen region.
static bool rectOverlapsScreen(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + w > ox) && (x < ox + SCREEN_W) &&
         (y + h > oy) && (y < oy + SCREEN_H);
}

// Prints milliseconds as seconds with one decimal place, for example 12.3s.
void printTimeMs(unsigned long ms) {
  unsigned long seconds = ms / 1000;
  unsigned int tenths = (ms % 1000) / 100;
  display.print(seconds);
  display.print('.');
  display.print(tenths);
  display.print('s');
}

// Draws a world-coordinate rectangle clipped to the selected logical screen.
 // Used for walls, overlay boxes, and borders.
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

// Draws a rectangular border in world coordinates.
void drawWorldBoxBorder(uint8_t logical, int16_t x, int16_t y, int16_t w, int16_t h) {
  drawWorldFilledRect(logical, x,     y,     w, 2, SSD1306_WHITE);
  drawWorldFilledRect(logical, x,     y+h-2, w, 2, SSD1306_WHITE);
  drawWorldFilledRect(logical, x,     y,     2, h, SSD1306_WHITE);
  drawWorldFilledRect(logical, x+w-2, y,     2, h, SSD1306_WHITE);
}

// Older overlay-style win screen kept for reference; final code uses renderWinScreen().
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

// Older overlay-style calibration screen kept for reference; final code uses renderCalibrationScreen().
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

// Renders one logical screen: maze walls, finish, start marker, and optional ball.
 // The same display buffer is reused for each selected OLED.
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

// Redraws the full six-screen maze. Used at startup and after reset.
void renderAllScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) {
    renderScreen(i, haveBall);
  }
}

// During gameplay, only redraw screens touched by the old or new ball position.
 // This reduces I2C traffic and improves responsiveness.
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

// Initializes one OLED by selecting its TCA channel and calling display.begin().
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


// Draws one screen of the clean win display. No maze is drawn behind it for readability.
void renderWinScreen(uint8_t logical) {
  uint8_t ch  = pgm_read_byte(&screenToChannel[logical]);
  uint8_t rot = pgm_read_byte(&screenRotation[logical]);

  tcaSelect(ch);
  display.setRotation(rot);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  // Clean, readable win lathe usert. No maze behind it.
  if (logical == 0) { // top-left
    display.setTextSize(1);
    display.setCursor(16, 26);
    display.print(F("***"));
  } else if (logical == 1) { // top-middle
    display.setTextSize(3);
    display.setCursor(18, 20);
    display.print(F("YOU"));
  } else if (logical == 2) { // top-right
    display.setTextSize(1);
    display.setCursor(16, 26);
    display.print(F("***"));
  } else if (logical == 3) { // bottom-left
    display.setTextSize(1);
    display.setCursor(8, 8);
    display.print(F("TIME"));
    display.setTextSize(2);
    display.setCursor(8, 28);
    printTimeMs(elapsedMs);
  } else if (logical == 4) { // bottom-middle
    display.setTextSize(3);
    display.setCursor(12, 18);
    display.print(F("WIN"));
  } else if (logical == 5) { // bottom-right
    display.setTextSize(1);
    display.setCursor(8, 6);
    display.print(F("BEST"));
    display.setTextSize(2);
    display.setCursor(8, 22);
    if (bestMs == 0) display.print(F("--.-"));
    else printTimeMs(bestMs);
    display.setTextSize(1);
    display.setCursor(8, 52);
    display.print(F("SHAKE RESET"));
  }

  display.display();
}

// Draws one screen of the hold-still calibration display.
void renderCalibrationScreen(uint8_t logical) {
  uint8_t ch  = pgm_read_byte(&screenToChannel[logical]);
  uint8_t rot = pgm_read_byte(&screenRotation[logical]);

  tcaSelect(ch);
  display.setRotation(rot);
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  if (logical == 1) {
    display.setTextSize(2);
    display.setCursor(7, 14);
    display.print(F("HOLD"));
    display.setCursor(7, 38);
    display.print(F("STILL"));
  } else if (logical == 4) {
    display.setTextSize(1);
    display.setCursor(12, 18);
    display.print(F("CALIBRATING"));
    display.setCursor(12, 34);
    display.print(F("NEW RUN"));
  } else {
    display.setTextSize(1);
    display.setCursor(28, 28);
    display.print(F("..."));
  }

  display.display();
}

// Draws the full six-screen win message.
void renderAllWinScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) renderWinScreen(i);
}

// Draws the full six-screen calibration message.
void renderAllCalibrationScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) renderCalibrationScreen(i);
}

// Switches from a non-play state back to gameplay and redraws the maze once.
void enterPlayModeAndRedrawMaze() {
  gameState = 0;
  oldGameState = 0;
  haveBall = true;
  oldBallX = ballX;
  oldBallY = ballY;
  renderAllScreens();
}

// Parses normal gameplay messages: B,x,y.
void handleBallLine(char *line) {
  // Expected: B,x,y
  char *p = line + 2;
  char *tok;

  tok = strtok(p, ",");
  if (!tok) return;
  int16_t newX = atoi(tok);

  tok = strtok(NULL, ",");
  if (!tok) return;
  int16_t newY = atoi(tok);

  if (newX < 0 || newX >= WORLD_W || newY < 0 || newY >= WORLD_H) {
    Serial.println(F("Rejected bad B line"));
    return;
  }

  if (gameState != 0) {
    ballX = newX;
    ballY = newY;
    enterPlayModeAndRedrawMaze();
    return;
  }

  oldBallX = ballX;
  oldBallY = ballY;
  ballX = newX;
  ballY = newY;
  haveBall = true;

  redrawAffectedScreens();
}

// Parses win messages: W,elapsedMs,bestMs.
void handleWinLine(char *line) {
  // Expected: W,elapsedMs,bestMs
  char *p = line + 2;
  char *tok;

  tok = strtok(p, ",");
  if (!tok) return;
  elapsedMs = strtoul(tok, NULL, 10);

  tok = strtok(NULL, ",");
  if (!tok) return;
  bestMs = strtoul(tok, NULL, 10);

  gameState = 1;
  oldGameState = 1;
  haveBall = false;

  Serial.print(F("WIN time="));
  Serial.print(elapsedMs);
  Serial.print(F(" best="));
  Serial.println(bestMs);

  renderAllWinScreens();
}

// Handles the C event from the Nano and displays the calibration screen.
void handleCalibrationLine() {
  gameState = 2;
  oldGameState = 2;
  haveBall = false;
  Serial.println(F("CALIBRATING screen"));
  renderAllCalibrationScreens();
}

// Handles the R event from the Nano and redraws the maze at the start position.
void handleResetLine() {
  Serial.println(F("RESET event"));
  gameState = 0;
  oldGameState = 255;
  haveBall = true;
  ballX = START_X;
  ballY = START_Y;
  oldBallX = ballX;
  oldBallY = ballY;
  renderAllScreens();
}

// Dispatches a complete serial line based on its first character.
void handleLine(char *line) {
  if (line[0] == 'B' && line[1] == ',') {
    handleBallLine(line);
  } else if (line[0] == 'W' && line[1] == ',') {
    handleWinLine(line);
  } else if (line[0] == 'C' && line[1] == '\0') {
    handleCalibrationLine();
  } else if (line[0] == 'R' && line[1] == '\0') {
    handleResetLine();
  }
}

// Reads bytes from the Nano until a full newline-terminated message is received.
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

// Initializes serial, I2C, all OLEDs, and draws the initial maze.
void setup() {
  Serial.begin(115200);
  nanoSerial.begin(9600);
  delay(50);

  Serial.println(F("=== CMPE 3815 maze ==="));
  Serial.println(F("V2: event serial, clean win/cal screens"));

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

// Main Uno loop: all display changes are driven by messages from the Nano.
void loop() {
  readNanoSerial();
}
