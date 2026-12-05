// Milestone 6 / V1 polish: Nano game logic with timer, best time,
// shake-to-reset, and hold-still calibration state.
//
// Purpose:
//   This is a polished Nano-side game controller. It reads the IMU, runs
//   ball physics and wall collision, detects the finish, tracks run time,
//   stores the best time during the current power cycle, and detects a shake
//   gesture to restart the game without re-uploading code.
//
// Serial protocol for this version:
//   B,x,y,state,elapsedMs,bestMs
//
// State values:
//   0 = playing
//   1 = won
//   2 = hold still / recalibrating

// Nano 33 BLE Rev2 -- 6-OLED IMU rolling maze
// V1 polish: wall collision + finish timer + best time + shake-to-reset + hold-still calibration state.
//
// Wiring:
//   Nano TX / Serial1 TX -> Uno D8
//   Nano GND             -> common ground
//
// Message format sent to Uno:
//   B,x,y,state,elapsedMs,bestMs\n
//
// state:
//   0 = playing
//   1 = won
//   2 = hold still / recalibrating

#include <Arduino_BMI270_BMM150.h>

// Virtual world dimensions match the six OLED lathe usert: 3 columns x 2 rows.
const int WORLD_W = 384;
const int WORLD_H = 128;
const int BALL_R  = 3;

const float START_X = 15.0;
const float START_Y = 115.0;

const int FINISH_X = 355;
const int FINISH_Y = 6;
const int FINISH_W = 22;
const int FINISH_H = 22;

struct Wall {
  int x;
  int y;
  int w;
  int h;
};

// Same wall list as the Uno maze renderer.
// Maze geometry. The Nano uses this for collision; the Uno uses the matching list for drawing.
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

// Ball state
float ballX = START_X;
float ballY = START_Y;
float velX = 0.0;
float velY = 0.0;

// IMU readings
float ax, ay, az;
float zeroAx = 0.0;
float zeroAy = 0.0;
float zeroAz = 0.0;

// Tuned gameplay constants. These control how the tilt feels in-hand.
const float sensitivity = 0.60;
const float friction    = 0.95;
const float maxVel      = 2.0;
const int SEND_DELAY_MS = 40;

// Axis signs. Direction signs tuned for the final physical orientation.
const float SIGN_X = -1.0;
const float SIGN_Y = 1.0;

// Collision tuning. 0.0 means stop at wall.
const float WALL_BOUNCE = 0.0;

// Shake reset tuning
const float SHAKE_THRESHOLD_G = 1.75;
const int SHAKE_COUNT_NEEDED = 3;
const unsigned long SHAKE_WINDOW_MS = 1000;
const unsigned long SHAKE_EVENT_GAP_MS = 120;
const unsigned long RESET_COOLDOWN_MS = 1800;

int shakeCount = 0;
unsigned long firstShakeTime = 0;
unsigned long lastShakeEventTime = 0;
unsigned long lastResetTime = 0;

byte state = 0;

// Timer state
unsigned long gameStartMs = 0;
unsigned long elapsedMs = 0;
unsigned long finalTimeMs = 0;
unsigned long bestTimeMs = 0;   // 0 means no best time yet

// Wait for a fresh IMU acceleration sample before using ax/ay/az.
void readAccelerationBlocking() {
  while (!IMU.accelerationAvailable()) {
    delay(2);
  }
  IMU.readAcceleration(ax, ay, az);
}

// Average several acceleration readings to define the neutral handheld position.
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

// Test whether the ball at (x,y) overlaps one rectangular wall.
bool ballOverlapsWall(float x, float y, const Wall &wall) {
  float left   = x - BALL_R;
  float right  = x + BALL_R;
  float top    = y - BALL_R;
  float bottom = y + BALL_R;

  return right  > wall.x && left < (wall.x + wall.w) &&
         bottom > wall.y && top  < (wall.y + wall.h);
}

// Check the proposed ball position against every wall in the maze.
bool collidesWithAnyWall(float x, float y) {
  for (int i = 0; i < NUM_WALLS; i++) {
    if (ballOverlapsWall(x, y, walls[i])) return true;
  }
  return false;
}

// Detect when the ball overlaps the rectangular finish zone.
bool ballInsideFinish() {
  float left   = ballX - BALL_R;
  float right  = ballX + BALL_R;
  float top    = ballY - BALL_R;
  float bottom = ballY + BALL_R;

  return right  > FINISH_X && left < (FINISH_X + FINISH_W) &&
         bottom > FINISH_Y && top  < (FINISH_Y + FINISH_H);
}

// Send the current ball/game state to the Uno over Serial1.
void sendBall() {
  unsigned long sendTime;

  if (state == 0) {
    sendTime = millis() - gameStartMs;
  } else if (state == 1) {
    sendTime = finalTimeMs;
  } else {
    sendTime = 0;
  }

  int sendX = (int)(ballX + 0.5);
  int sendY = (int)(ballY + 0.5);

  Serial1.print("B,");
  Serial1.print(sendX);
  Serial1.print(',');
  Serial1.print(sendY);
  Serial1.print(',');
  Serial1.print(state);
  Serial1.print(',');
  Serial1.print(sendTime);
  Serial1.print(',');
  Serial1.println(bestTimeMs);

  Serial.print("B,");
  Serial.print(sendX);
  Serial.print(',');
  Serial.print(sendY);
  Serial.print(", s=");
  Serial.print(state);
  Serial.print(" t=");
  Serial.print(sendTime);
  Serial.print(" best=");
  Serial.println(bestTimeMs);
}

void startNewRun() {
  ballX = START_X;
  ballY = START_Y;
  velX = 0.0;
  velY = 0.0;
  elapsedMs = 0;
  finalTimeMs = 0;
  gameStartMs = millis();
  state = 0;
  sendBall();
}

void beginResetCalibration() {
  state = 2;
  velX = 0.0;
  velY = 0.0;
  shakeCount = 0;
  lastResetTime = millis();

  // Tell Uno to show HOLD STILL before calibration starts.
  sendBall();
  Serial.println("Shake reset detected. Tell user: HOLD STILL.");

  delay(1500);
  calibrateNeutral();
  startNewRun();

  Serial.println("Game reset. New run started.");
}

// Detect an intentional shake by counting acceleration-magnitude spikes.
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

// Main game physics update: read IMU, apply tilt, handle collision/state.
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

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);

  delay(1000);

  if (!IMU.begin()) {
    Serial.println("IMU failed to start!");
    while (1) {}
  }

  Serial.println("Nano V1: wall collision + timer + shake reset.");
  calibrateNeutral();
  startNewRun();
}

void loop() {
  updatePhysics();
  sendBall();
  delay(SEND_DELAY_MS);
}
