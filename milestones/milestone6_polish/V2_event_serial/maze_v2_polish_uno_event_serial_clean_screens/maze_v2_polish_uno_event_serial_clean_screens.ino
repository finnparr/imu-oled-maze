// CMPE 3815 -- 6-OLED IMU-controlled rolling-ball maze
// -----------------------------------------------------------------------------
// UNO DISPLAY CONTROLLER -- V2 POLISH VERSION
//
// Role of this file:
//   The Arduino Uno is used only as the display controller. It receives compact
//   serial messages from the Nano and renders the maze/ball/game screens across
//   six SSD1306 OLED displays through a TCA9548A I2C multiplexer.
//
// Why this architecture is used:
//   The Nano handles IMU sensing and game physics, while the Uno handles I2C
//   display output. This separation was chosen after the Nano's I2C behavior
//   was unreliable with the OLED/TCA hardware.
//
// Event-based serial protocol from Nano -> Uno:
//   B,x,y        Normal gameplay ball update. Redraw only affected screens.
//   W,time,best  Win event. Draw clean win screen once.
//   C            Calibration event. Draw HOLD STILL screen once.
//   R            Reset event. Redraw the full maze and return to play mode.
//
// Important display strategy:
//   SSD1306 OLED updates are expensive because each update sends a full
//   1024-byte display buffer over I2C. To reduce lag, this sketch does NOT
//   redraw all six OLEDs for every ball update. It only redraws screens that
//   contain the old ball position or new ball position.
// -----------------------------------------------------------------------------

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <avr/pgmspace.h>

// I2C addresses. TCA is the multiplexer; every OLED uses the same 7-bit address.
// Some OLED boards label this as 0x78, but Arduino uses the 7-bit address 0x3C.
#define TCA_ADDR  0x70
#define OLED_ADDR 0x3C

// One-way serial from Nano to Uno. D8 receives Nano Serial1 TX.
// D9 is unused but required by the SoftwareSerial constructor.
SoftwareSerial nanoSerial(8, 9); // RX = D8 from Nano TX, TX unused

// Display/world geometry. Six 128x64 OLEDs form one 384x128 virtual world.
#define SCREEN_W      128
#define SCREEN_H       64
#define WORLD_W       384
#define WORLD_H       128
#define NUM_SCREENS     6
#define BALL_R          3

// One shared SSD1306 object is reused for all six displays.
// The Uno does not have enough SRAM for six separate 1024-byte display buffers.
Adafruit_SSD1306 display(SCREEN_W, SCREEN_H, &Wire, -1);

// Logical screen order is top-left to bottom-right. The physical TCA channel
// order is different because CH0-CH2 are the bottom row and CH3-CH5 are top.
// The top row is physically upside down, so those screens use rotation 2.
//
// Logical screen lathe usert:
//   [0]->CH3  [1]->CH4  [2]->CH5
//   [3]->CH0  [4]->CH1  [5]->CH2
const uint8_t screenToChannel[NUM_SCREENS] PROGMEM = { 3, 4, 5, 0, 1, 2 };
const uint8_t screenRotation[NUM_SCREENS] PROGMEM = { 2, 2, 2, 0, 0, 0 };

// Wall rectangles are stored in world coordinates. The Uno uses this list for
// drawing, and the Nano has a matching list for collision detection.
struct Wall { int16_t x, y, w, h; };

// Store the wall list in program memory to protect the Uno's very limited SRAM.
// Each wall is {x, y, width, height} in the 384x128 maze coordinate system.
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

// Current and previous ball positions. Previous position is saved so the Uno
// can erase/redraw only the screens affected by ball movement.
int16_t ballX = START_X;
int16_t ballY = START_Y;
int16_t oldBallX = START_X;
int16_t oldBallY = START_Y;
uint8_t gameState = 0;
uint8_t oldGameState = 255;
bool haveBall = false;

unsigned long elapsedMs = 0;
unsigned long bestMs = 0;

// Incoming serial line buffer. Messages are short, but the buffer leaves room
// for the longest win event: W,elapsedMs,bestMs.
char lineBuffer[56];
uint8_t lineIndex = 0;

// Disable every TCA output channel. This prevents two same-address OLEDs from
// being active on the I2C bus at the same time during normal rendering.
static void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)0x00);
  Wire.endTransmission();
}

// Select exactly one TCA channel before drawing to an OLED. The bit mask
// 1 << ch enables only the requested display channel.
static void tcaSelect(uint8_t ch) {
  tcaOff();
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1 << ch));
  Wire.endTransmission();
}

// Debug helper used during development to confirm that the Uno still had enough
// SRAM available after the display buffer, wall list, and serial buffer.
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

// Returns true if a circle's bounding box touches a logical screen. This is used
// to decide which OLEDs need to be redrawn when the ball moves or crosses seams.
static bool circleOverlapsScreen(int16_t x, int16_t y, int16_t r, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + r >= ox) && (x - r < ox + SCREEN_W) &&
         (y + r >= oy) && (y - r < oy + SCREEN_H);
}

// Returns true if a world-coordinate rectangle overlaps a logical OLED region.
// Used for start/finish markers and general world-rectangle clipping.
static bool rectOverlapsScreen(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t logical) {
  uint8_t col = logical % 3;
  uint8_t row = logical / 3;
  int16_t ox = (int16_t)col * SCREEN_W;
  int16_t oy = (int16_t)row * SCREEN_H;

  return (x + w > ox) && (x < ox + SCREEN_W) &&
         (y + h > oy) && (y < oy + SCREEN_H);
}

// Print milliseconds as seconds with one decimal place, e.g. 84250 -> 84.2s.
// This keeps the win screen readable on small OLEDs.
void printTimeMs(unsigned long ms) {
  unsigned long seconds = ms / 1000;
  unsigned int tenths = (ms % 1000) / 100;
  display.print(seconds);
  display.print('.');
  display.print(tenths);
  display.print('s');
}

// Draw a filled rectangle given in world coordinates onto one logical screen.
// The function clips the rectangle to the current 128x64 screen before drawing.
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

// Draw a rectangular outline in world coordinates by drawing four clipped bars.
void drawWorldBoxBorder(uint8_t logical, int16_t x, int16_t y, int16_t w, int16_t h) {
  drawWorldFilledRect(logical, x,     y,     w, 2, SSD1306_WHITE);
  drawWorldFilledRect(logical, x,     y+h-2, w, 2, SSD1306_WHITE);
  drawWorldFilledRect(logical, x,     y,     2, h, SSD1306_WHITE);
  drawWorldFilledRect(logical, x+w-2, y,     2, h, SSD1306_WHITE);
}

// Older overlay-style win screen function. Kept for compatibility with the
// general renderScreen state logic, but the V2 event system uses the cleaner
// renderWinScreen() function below for the actual win event.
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

// Older overlay-style calibration display. The event system uses the cleaner
// renderCalibrationScreen() function below when the Nano sends C.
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

// Render one logical screen of the normal maze. This reconstructs the screen
// from the static wall list, start/finish markers, and optional ball position.
// Only one OLED is selected through the TCA before display.display() is called.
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

  // Draw every wall segment that intersects this screen. The wall list is kept
  // in PROGMEM, so each wall is copied into a local variable before use.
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

  // Finish marker is drawn from world coordinates so it stays aligned with the
  // Nano's collision/finish logic.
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

  // Start marker shows the initial ball location even before a serial update.
  if (circleOverlapsScreen(START_X, START_Y, 4, logical)) {
    int16_t lx = START_X - originX;
    int16_t ly = START_Y - originY;
    display.drawCircle(lx, ly, 4, SSD1306_WHITE);
    display.drawPixel(lx, ly, SSD1306_WHITE);
  }

  // Draw the live ball only during active gameplay. The ball may overlap more
  // than one screen near a seam, so each screen checks overlap independently.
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

// Full refresh of all six OLEDs. Used at startup, reset, and other state changes.
// Normal gameplay avoids this when possible because it is slower.
void renderAllScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) {
    renderScreen(i, haveBall);
  }
}

// Redraw only the OLEDs affected by ball movement. This is the main performance
// optimization: when the ball stays on one screen, only that screen is updated;
// when the ball crosses a seam, the old and new/neighbor screens are updated.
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

// Initialize one physical OLED by selecting its TCA channel first. The same
// Adafruit display object is reused for every OLED channel.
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


// Draw a clean win screen on one OLED. Unlike the overlay version, this clears
// the maze background so the text is readable. The total win message is spread
// across the 3x2 OLED grid.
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
    display.print(F("SHAKE 3X TO RESET"));
  }

  display.display();
}

// Draw one screen of the hold-still/calibration message after the Nano detects
// a shake reset. This tells the user when to keep the device steady.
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

// Draw the full six-screen win display once when a W event arrives.
void renderAllWinScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) renderWinScreen(i);
}

// Draw the full six-screen calibration display once when a C event arrives.
void renderAllCalibrationScreens() {
  for (uint8_t i = 0; i < NUM_SCREENS; i++) renderCalibrationScreen(i);
}

// Called when a ball update arrives after a win/calibration screen. This returns
// the Uno to gameplay mode and redraws the entire maze once.
void enterPlayModeAndRedrawMaze() {
  gameState = 0;
  oldGameState = 0;
  haveBall = true;
  oldBallX = ballX;
  oldBallY = ballY;
  renderAllScreens();
}

// Parse a normal gameplay message: B,x,y. These are frequent messages, so the
// handler keeps work minimal and redraws only the affected OLEDs.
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

// Parse a win event: W,elapsedMs,bestMs. This event is sent once when the Nano
// detects the finish, so it is safe to redraw all six screens for the win display.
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

// Handle C event from Nano. The Nano sends this before recalibrating after a
// shake reset, so the user knows to hold the device still.
void handleCalibrationLine() {
  gameState = 2;
  oldGameState = 2;
  haveBall = false;
  Serial.println(F("CALIBRATING screen"));
  renderAllCalibrationScreens();
}

// Handle R event from Nano. This means calibration is finished and a new run is
// starting, so redraw the normal maze from the start position.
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

// Route a completed serial line to the correct parser based on its first letter.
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

// Non-blocking serial reader. Characters are collected until a newline arrives,
// then the completed message is parsed. Overflow resets the buffer to avoid
// parsing a corrupted message.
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

// Initialize serial, I2C, all six OLEDs, and the initial maze screen.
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

// Main loop stays lightweight. The Uno simply waits for Nano messages and
// redraws displays only when a message requires it.
void loop() {
  readNanoSerial();
}
