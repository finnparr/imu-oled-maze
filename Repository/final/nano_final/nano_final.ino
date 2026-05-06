/*
  Nano Final Code -- IMU-Controlled Rolling Ball Maze

  Role of this board:
  - Reads the onboard IMU on the Arduino Nano 33 BLE Rev2.
  - Converts device tilt into ball velocity and position.
  - Checks wall collision using the same maze wall matrix used by the Uno.
  - Tracks win state, elapsed time, best time, and shake-to-reset.
  - Sends compact event messages to the Uno display controller.

  Serial protocol sent to Uno:
    B,x,y              normal gameplay ball position
    W,elapsedMs,bestMs win event with run time and best time
    C                  calibration/hold-still event
    R                  reset event; tells Uno to redraw maze

  Wiring:
    Nano TX / Serial1 TX -> Uno D8
    Nano GND             -> common ground
*/

#include <Arduino_BMI270_BMM150.h>

// Full virtual maze size: six 128x64 OLEDs arranged as 3 columns by 2 rows.
const int WORLD_W = 384;
const int WORLD_H = 128;
const int BALL_R  = 3;

// Ball start location in world coordinates.
const float START_X = 15.0;
const float START_Y = 115.0;

// Rectangular finish zone in the top-right of the virtual maze.
const int FINISH_X = 355;
const int FINISH_Y = 6;
const int FINISH_W = 22;
const int FINISH_H = 22;

// One rectangular maze wall. The same wall list must also exist in the Uno code.
struct Wall {
  int x;
  int y;
  int w;
  int h;
};

// Maze geometry in world coordinates. The Nano uses this for collision detection.
const Wall walls[] = {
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
const int NUM_WALLS = sizeof(walls) / sizeof(walls[0]);

// Current ball position and velocity. Position is sent to the Uno; velocity stays internal.
float ballX = START_X;
float ballY = START_Y;
float velX = 0.0;
float velY = 0.0;

// Raw acceleration readings and calibrated neutral offsets.
float ax, ay, az;
float zeroAx = 0.0;
float zeroAy = 0.0;
float zeroAz = 0.0;

// Tuned gameplay constants. These were adjusted by play-testing the physical device.
const float sensitivity = 0.60;
const float friction    = 0.95;
const float maxVel      = 4.0;
const int SEND_DELAY_MS = 40;

const float SIGN_X = -1.0;
const float SIGN_Y = 1.0;
const float WALL_BOUNCE = -0.6;

// Shake-reset tuning. Multiple acceleration spikes are required to avoid accidental resets.
const float SHAKE_THRESHOLD_G = 1.75;
const int SHAKE_COUNT_NEEDED = 3;
const unsigned long SHAKE_WINDOW_MS = 1000;
const unsigned long SHAKE_EVENT_GAP_MS = 120;
const unsigned long RESET_COOLDOWN_MS = 1800;

int shakeCount = 0;
unsigned long firstShakeTime = 0;
unsigned long lastShakeEventTime = 0;
unsigned long lastResetTime = 0;

// Game state: 0 = playing, 1 = won, 2 = calibrating/hold-still.
byte state = 0;

// Timing variables. Best time is kept only while the Nano remains powered.
unsigned long gameStartMs = 0;
unsigned long finalTimeMs = 0;
unsigned long bestTimeMs = 0;
bool winEventSent = false;

// Waits for a fresh IMU acceleration sample and stores it in ax, ay, az.
void readAccelerationBlocking() {
  while (!IMU.accelerationAvailable()) {
    delay(2);
  }
  IMU.readAcceleration(ax, ay, az);
}

// Records the user's current holding position as neutral.
 // Averaging multiple samples reduces noise and makes the ball less likely to drift.
void calibrateNeutral() {
  const int N = 40;
  float sumAx = 0.0;
  float sumAy = 0.0;
  float sumAz = 0.0;

  Serial.println("Calibrating neutral. Hold device flat/still...");
  delay(500);

  for (int i = 0; i < N; i++) {
    readAccelerationBlocking();
    sumAx += ax;
    sumAy += ay;
    sumAz += az;
    delay(20);
  }

  zeroAx = sumAx / N;
  zeroAy = sumAy / N;
  zeroAz = sumAz / N;

  Serial.print("Neutral ax,ay,az = ");
  Serial.print(zeroAx, 3);
  Serial.print(", ");
  Serial.print(zeroAy, 3);
  Serial.print(", ");
  Serial.println(zeroAz, 3);
}

// Returns true if the ball's bounding box overlaps a rectangular wall.
 // The ball is drawn as a circle, but a bounding box is fast and reliable for collision.
bool ballOverlapsWall(float x, float y, const Wall &wall) {
  float left   = x - BALL_R;
  float right  = x + BALL_R;
  float top    = y - BALL_R;
  float bottom = y + BALL_R;

  return right  > wall.x && left < (wall.x + wall.w) &&
         bottom > wall.y && top  < (wall.y + wall.h);
}

// Checks a proposed ball position against every wall in the maze.
bool collidesWithAnyWall(float x, float y) {
  for (int i = 0; i < NUM_WALLS; i++) {
    if (ballOverlapsWall(x, y, walls[i])) return true;
  }
  return false;
}

// Checks whether the ball overlaps the finish zone.
bool ballInsideFinish() {
  float left   = ballX - BALL_R;
  float right  = ballX + BALL_R;
  float top    = ballY - BALL_R;
  float bottom = ballY + BALL_R;

  return right  > FINISH_X && left < (FINISH_X + FINISH_W) &&
         bottom > FINISH_Y && top  < (FINISH_Y + FINISH_H);
}

// Sends the current ball position to the Uno during normal gameplay.
 // Short messages reduce serial parsing work and avoid unnecessary display redraws.
void sendBallPosition() {
  int sendX = (int)(ballX + 0.5);
  int sendY = (int)(ballY + 0.5);

  Serial1.print("B,");
  Serial1.print(sendX);
  Serial1.print(',');
  Serial1.println(sendY);

  Serial.print("B,");
  Serial.print(sendX);
  Serial.print(',');
  Serial.println(sendY);
}

// Sends final run time and best time once when the finish is reached.
void sendWinEvent() {
  Serial1.print("W,");
  Serial1.print(finalTimeMs);
  Serial1.print(',');
  Serial1.println(bestTimeMs);

  Serial.print("W,");
  Serial.print(finalTimeMs);
  Serial.print(',');
  Serial.println(bestTimeMs);
}

// Tells the Uno to show the hold-still calibration screen.
void sendCalibratingEvent() {
  Serial1.println("C");
  Serial.println("C");
}

// Tells the Uno to redraw the normal maze after calibration/reset.
void sendResetEvent() {
  Serial1.println("R");
  Serial.println("R");
}

// Resets the ball and timer at the beginning of a new run.
void startNewRun() {
  ballX = START_X;
  ballY = START_Y;
  velX = 0.0;
  velY = 0.0;
  finalTimeMs = 0;
  gameStartMs = millis();
  state = 0;
  winEventSent = false;

  sendResetEvent();
  delay(80);
  sendBallPosition();
}

// Starts the shake-reset sequence: show calibration screen, recalibrate, then restart.
void beginResetCalibration() {
  state = 2;
  velX = 0.0;
  velY = 0.0;
  shakeCount = 0;
  lastResetTime = millis();

  sendCalibratingEvent();
  Serial.println("Shake reset detected. Tell user: HOLD STILL.");

  delay(1500);
  calibrateNeutral();
  startNewRun();

  Serial.println("Game reset. New run started.");
}

// Detects a deliberate shake by looking for multiple acceleration magnitude spikes.
 // Using acceleration magnitude works no matter how the device is oriented.
bool shakeResetDetected(float axNow, float ayNow, float azNow) {
  float accelMag = sqrt(axNow * axNow + ayNow * ayNow + azNow * azNow);
  unsigned long now = millis();

  if (now - lastResetTime < RESET_COOLDOWN_MS) return false;

  if (shakeCount > 0 && now - firstShakeTime > SHAKE_WINDOW_MS) {
    shakeCount = 0;
  }

  if (accelMag > SHAKE_THRESHOLD_G && now - lastShakeEventTime > SHAKE_EVENT_GAP_MS) {
    lastShakeEventTime = now;

    if (shakeCount == 0) firstShakeTime = now;
    shakeCount++;

    Serial.print("Shake spike ");
    Serial.print(shakeCount);
    Serial.print(" mag=");
    Serial.println(accelMag, 2);

    if (shakeCount >= SHAKE_COUNT_NEEDED && now - firstShakeTime <= SHAKE_WINDOW_MS) {
      shakeCount = 0;
      return true;
    }
  }

  return false;
}

// Main game update: read IMU, handle reset/win states, update velocity/position, and check collision.
void updatePhysics() {
  readAccelerationBlocking();

  // Always allow shake reset, even after winning.
  if (shakeResetDetected(ax, ay, az)) {
    beginResetCalibration();
    return;
  }

  if (state == 1) {
    velX = 0.0;
    velY = 0.0;
    return;
  }

  if (state != 0) return;

  float tiltX = SIGN_X * (ax - zeroAx);
  float tiltY = SIGN_Y * (ay - zeroAy);

  if (tiltX > -0.025 && tiltX < 0.025) tiltX = 0.0;
  if (tiltY > -0.025 && tiltY < 0.025) tiltY = 0.0;

  velX += tiltX * sensitivity;
  velY += tiltY * sensitivity;

  velX *= friction;
  velY *= friction;

  if (velX >  maxVel) velX =  maxVel;
  if (velX < -maxVel) velX = -maxVel;
  if (velY >  maxVel) velY =  maxVel;
  if (velY < -maxVel) velY = -maxVel;

  float newX = ballX + velX;
  if (!collidesWithAnyWall(newX, ballY)) {
    ballX = newX;
  } else {
    velX *= WALL_BOUNCE;
  }

  float newY = ballY + velY;
  if (!collidesWithAnyWall(ballX, newY)) {
    ballY = newY;
  } else {
    velY *= WALL_BOUNCE;
  }

  if (ballX < BALL_R) {
    ballX = BALL_R;
    velX *= WALL_BOUNCE;
  }
  if (ballX > WORLD_W - 1 - BALL_R) {
    ballX = WORLD_W - 1 - BALL_R;
    velX *= WALL_BOUNCE;
  }
  if (ballY < BALL_R) {
    ballY = BALL_R;
    velY *= WALL_BOUNCE;
  }
  if (ballY > WORLD_H - 1 - BALL_R) {
    ballY = WORLD_H - 1 - BALL_R;
    velY *= WALL_BOUNCE;
  }

  if (ballInsideFinish()) {
    state = 1;
    velX = 0.0;
    velY = 0.0;
    finalTimeMs = millis() - gameStartMs;

    if (bestTimeMs == 0 || finalTimeMs < bestTimeMs) {
      bestTimeMs = finalTimeMs;
    }

    Serial.println("FINISH reached!");
  }
}

// Initializes serial communication and the IMU, then calibrates and starts the first run.
void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);

  delay(1000);

  if (!IMU.begin()) {
    Serial.println("IMU failed to start!");
    while (1) {}
  }

  Serial.println("Nano V2: event serial + wall collision + timer + shake reset.");
  calibrateNeutral();
  startNewRun();
}

// Runs the game at a fixed update rate. Ball positions are sent during play;
 // win events are sent once so the Uno does not repeatedly redraw the win screen.
void loop() {
  updatePhysics();

  if (state == 0) {
    sendBallPosition();
  } else if (state == 1 && !winEventSent) {
    sendWinEvent();
    winEventSent = true;
  }

  delay(SEND_DELAY_MS);
}
