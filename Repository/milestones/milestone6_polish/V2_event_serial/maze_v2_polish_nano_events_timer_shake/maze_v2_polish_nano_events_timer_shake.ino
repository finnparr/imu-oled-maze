// Nano 33 BLE Rev2 -- 6-OLED IMU-controlled rolling-ball maze
// -----------------------------------------------------------------------------
// NANO GAME CONTROLLER -- V2 POLISH VERSION
//
// Role of this file:
//   The Nano is the sensor and game-logic controller. It reads the onboard IMU,
//   calibrates a neutral handheld position, updates ball physics, checks wall
//   collision, detects the finish, tracks time, and handles shake-to-reset.
//
// Relationship to the Uno:
//   The Uno is only the display controller. The Nano sends compact serial events
//   to the Uno so the Uno can redraw the OLED maze without doing any physics.
//
// Event-based serial protocol from Nano -> Uno:
//   B,x,y        Normal gameplay ball update. Sent repeatedly during play.
//   W,time,best  Win event. Sent once when the finish is reached.
//   C            Calibration event. Sent before recalibrating after shake reset.
//   R            Reset event. Sent when a new run starts.
//
// Wiring:
//   Nano TX / Serial1 TX -> Uno D8
//   Nano GND             -> common ground
//
// Notes:
//   The game uses accelerometer deltas from a neutral calibration instead of
//   absolute roll/pitch angles. This made the control feel better with the
//   physical mounting/orientation of the Nano inside the handheld device.
// -----------------------------------------------------------------------------

#include <Arduino_BMI270_BMM150.h>

// Full virtual maze size made from six 128x64 OLEDs arranged 3 columns by 2 rows.
const int WORLD_W = 384;
const int WORLD_H = 128;
const int BALL_R  = 3;

// Starting ball position near the bottom-left of the maze.
const float START_X = 15.0;
const float START_Y = 115.0;

// Finish zone in the top-right of the maze. It must match the Uno renderer.
const int FINISH_X = 355;
const int FINISH_Y = 6;
const int FINISH_W = 22;
const int FINISH_H = 22;

// Rectangular wall segment. The Nano uses these rectangles for collision; the
// Uno has the matching list for drawing. Keeping both lists matched is critical.
struct Wall {
  int x;
  int y;
  int w;
  int h;
};

// Maze wall list in world coordinates. Each entry is {x, y, width, height}.
// The first four walls are the outer border; the rest are internal maze walls.
const Wall walls[] = {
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
const int NUM_WALLS = sizeof(walls) / sizeof(walls[0]);

// Ball position and velocity are stored as floats so the motion can accumulate
// smoothly even though the Uno ultimately receives integer pixel coordinates.
float ballX = START_X;
float ballY = START_Y;
float velX = 0.0;
float velY = 0.0;

// Current accelerometer readings and neutral calibration readings.
// zeroA* values are captured while the user holds the device still.
float ax, ay, az;
float zeroAx = 0.0;
float zeroAy = 0.0;
float zeroAz = 0.0;

// Tuned gameplay constants. These were adjusted by physically playing the game.
// sensitivity: tilt-to-acceleration strength
// friction:    velocity damping each frame
// maxVel:      speed cap to keep control and collision stable
// SEND_DELAY:  output/update period; 40 ms is about 25 updates per second
const float sensitivity = 0.60;
const float friction    = 0.95;
const float maxVel      = 2.0;
const int SEND_DELAY_MS = 40;

// Axis sign corrections. These make the ball move in the direction that feels
// natural for the physical orientation of the Nano in the handheld device.
const float SIGN_X = -1.0;
const float SIGN_Y = 1.0;
const float WALL_BOUNCE = -0.5;

// Shake-reset settings. A reset requires several acceleration spikes within a
// short time window so normal gameplay tilt does not accidentally reset the game.
const float SHAKE_THRESHOLD_G = 1.75;
const int SHAKE_COUNT_NEEDED = 3;
const unsigned long SHAKE_WINDOW_MS = 1000;
const unsigned long SHAKE_EVENT_GAP_MS = 120;
const unsigned long RESET_COOLDOWN_MS = 1800;

int shakeCount = 0;
unsigned long firstShakeTime = 0;
unsigned long lastShakeEventTime = 0;
unsigned long lastResetTime = 0;

// Game states:
//   0 = playing
//   1 = won/frozen, waiting for shake reset
//   2 = calibrating after shake reset
byte state = 0;

// Timing variables. Best time is stored only while the Nano remains powered.
unsigned long gameStartMs = 0;
unsigned long finalTimeMs = 0;
unsigned long bestTimeMs = 0;
bool winEventSent = false;

// Wait for a fresh accelerometer sample and store it in ax, ay, az. Blocking is
// acceptable here because this sketch's timing is simple and update rates are low.
void readAccelerationBlocking() {
  while (!IMU.accelerationAvailable()) {
    delay(2);
  }
  IMU.readAcceleration(ax, ay, az);
}

// Average several accelerometer readings while the device is held still. This
// neutral position becomes the zero-tilt reference for the rolling-ball control.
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

// Check whether the ball's bounding box overlaps a wall rectangle. The ball is
// drawn as a circle, but bounding-box collision is simple and reliable here.
bool ballOverlapsWall(float x, float y, const Wall &wall) {
  float left   = x - BALL_R;
  float right  = x + BALL_R;
  float top    = y - BALL_R;
  float bottom = y + BALL_R;

  return right  > wall.x && left < (wall.x + wall.w) &&
         bottom > wall.y && top  < (wall.y + wall.h);
}

// Test a proposed ball center against every maze wall. Used before accepting
// X and Y movement updates.
bool collidesWithAnyWall(float x, float y) {
  for (int i = 0; i < NUM_WALLS; i++) {
    if (ballOverlapsWall(x, y, walls[i])) return true;
  }
  return false;
}

// Detect whether the ball overlaps the finish rectangle. This triggers the win
// state, freezes the ball, and records the run time.
bool ballInsideFinish() {
  float left   = ballX - BALL_R;
  float right  = ballX + BALL_R;
  float top    = ballY - BALL_R;
  float bottom = ballY + BALL_R;

  return right  > FINISH_X && left < (FINISH_X + FINISH_W) &&
         bottom > FINISH_Y && top  < (FINISH_Y + FINISH_H);
}

// Send a compact normal-gameplay update to the Uno. These messages are sent
// frequently, so they include only the ball position.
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

// Send final run time and best time once when the ball reaches the finish.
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

// Tell the Uno to show the HOLD STILL / CALIBRATING screen.
void sendCalibratingEvent() {
  Serial1.println("C");
  Serial.println("C");
}

// Tell the Uno that a new run is beginning and the maze should be redrawn.
void sendResetEvent() {
  Serial1.println("R");
  Serial.println("R");
}

// Reset game variables for a new run, restart the timer, and notify the Uno.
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

// Full shake-reset sequence. The Nano first tells the Uno to display a hold-still
// screen, waits briefly, recalibrates neutral, and then starts a new run.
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

// Detect an intentional shake by counting acceleration-magnitude spikes. Using
// vector magnitude works no matter how the device is oriented during the shake.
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

// Main game physics update. This function reads the IMU, handles reset/win
// states, converts tilt into velocity, checks wall collision, and detects finish.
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

  // Use acceleration relative to the calibrated neutral position. This avoids
  // relying on absolute roll/pitch angles, which were awkward for this mounting.
  float tiltX = SIGN_X * (ax - zeroAx);
  float tiltY = SIGN_Y * (ay - zeroAy);

  if (tiltX > -0.025 && tiltX < 0.025) tiltX = 0.0;
  if (tiltY > -0.025 && tiltY < 0.025) tiltY = 0.0;

  // Tilt acts like acceleration. Friction damps velocity so the ball can be
  // controlled instead of coasting forever.
  velX += tiltX * sensitivity;
  velY += tiltY * sensitivity;

  velX *= friction;
  velY *= friction;

  if (velX >  maxVel) velX =  maxVel;
  if (velX < -maxVel) velX = -maxVel;
  if (velY >  maxVel) velY =  maxVel;
  if (velY < -maxVel) velY = -maxVel;

  // Move X and Y separately. This lets the ball slide along walls instead of
  // getting stuck whenever a diagonal movement contacts a wall.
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

// Initialize USB debug serial, Nano-to-Uno serial, IMU, neutral calibration,
// and the first run.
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

// Update game state, then send either frequent ball updates or one-time win
// events. The delay sets the overall game update period.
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
