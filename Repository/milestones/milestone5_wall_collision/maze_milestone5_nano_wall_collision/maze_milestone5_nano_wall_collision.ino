// Milestone 5: Nano IMU physics with rectangular maze wall collision.
//
// Purpose:
//   This sketch extends the IMU-controlled ball by adding collision against
//   the same rectangular maze wall list used by the Uno renderer. The Nano
//   becomes the game-logic controller: it decides where the ball is allowed
//   to move and sends the legal position to the Uno.
//
// What this milestone tests:
//   - wall list shared between drawing and collision
//   - ball-vs-rectangle collision using a radius-based bounding box
//   - separate X/Y movement checks so the ball can slide along walls
//   - finish detection and basic win state

// WORKING VERSION. DONT TOUCH. v1 WORKING YAYYY. EVEN WITH 
// WIN CONDITION. Win screen isnt great. no way to reset after a win
// May touch ball/wall physics with the constant of wall_bounce

// Nano 33 BLE Rev2 IMU ball sender for CMPE 3815 maze
// Milestone 5A: IMU controls ball position WITH rectangular maze wall collision.
//
// Wiring:
//   Nano TX / Serial1 TX -> Uno D8
//   Nano GND             -> common ground
//
// Message format sent to Uno:
//   B,x,y,state\n

#include <Arduino_BMI270_BMM150.h>

// Virtual world dimensions match the six OLED lathe usert: 3 columns x 2 rows.
const int WORLD_W = 384;
const int WORLD_H = 128;
const int BALL_R  = 3;

const float START_X = 15.0;
const float START_Y = 115.0;

// Finish zone should match the Uno renderer.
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

// Same maze geometry as the Uno renderer, in world coordinates.
// Keep this list matched to the Uno wall list.
// Maze geometry. The Nano uses this for collision; the Uno uses the matching list for drawing.
const Wall walls[] = {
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

// Tuned constants from the no-collision milestone.
// Tuned gameplay constants. These control how the tilt feels in-hand.
const float sensitivity = 0.60;
const float friction    = 0.95;
const float maxVel      = 2.0;
const int SEND_DELAY_MS = 40;

// Axis signs. Direction signs tuned for the final physical orientation.
const float SIGN_X = -1.0;
const float SIGN_Y = 1.0;

// Collision tuning.
// Stop is easier than bounce for a handheld maze. Small bounce can be added later.
const float WALL_BOUNCE = 0.0;   // 0.0 = stop on wall, -0.15 = tiny bounce

byte state = 0; // 0 = playing, 1 = won, 2 = reset/hole later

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

  bool overlapX = right > wall.x && left < (wall.x + wall.w);
  bool overlapY = bottom > wall.y && top < (wall.y + wall.h);
  return overlapX && overlapY;
}

// Check the proposed ball position against every wall in the maze.
bool collidesWithAnyWall(float x, float y) {
  for (int i = 0; i < NUM_WALLS; i++) {
    if (ballOverlapsWall(x, y, walls[i])) {
      return true;
    }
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

void resetBall() {
  ballX = START_X;
  ballY = START_Y;
  velX = 0.0;
  velY = 0.0;
  state = 0;
}

// Send the current ball/game state to the Uno over Serial1.
void sendBall() {
  int sendX = (int)(ballX + 0.5);
  int sendY = (int)(ballY + 0.5);

  Serial1.print("B,");
  Serial1.print(sendX);
  Serial1.print(',');
  Serial1.print(sendY);
  Serial1.print(',');
  Serial1.println(state);

  Serial.print("B,");
  Serial.print(sendX);
  Serial.print(',');
  Serial.print(sendY);
  Serial.print(", s=");
  Serial.print(state);
  Serial.print(" | vx=");
  Serial.print(velX, 2);
  Serial.print(" vy=");
  Serial.println(velY, 2);
}

// Main game physics update: read IMU, apply tilt, handle collision/state.
void updatePhysics() {
  readAccelerationBlocking();

  if (state == 1) {
    // Won: freeze the ball in place. Reset by resetting the Nano for now.
    velX = 0.0;
    velY = 0.0;
    return;
  }

  float tiltX = SIGN_X * (ax - zeroAx);
  float tiltY = SIGN_Y * (ay - zeroAy);

  // Small deadband to prevent drift when held still.
  if (abs(tiltX) < 0.025) tiltX = 0.0;
  if (abs(tiltY) < 0.025) tiltY = 0.0;

  velX += tiltX * sensitivity;
  velY += tiltY * sensitivity;

  velX *= friction;
  velY *= friction;

  // Speed cap
  if (velX >  maxVel) velX =  maxVel;
  if (velX < -maxVel) velX = -maxVel;
  if (velY >  maxVel) velY =  maxVel;
  if (velY < -maxVel) velY = -maxVel;

  // Move X first. If it hits a wall, cancel/damp X only.
  float newX = ballX + velX;
  if (!collidesWithAnyWall(newX, ballY)) {
    ballX = newX;
  } else {
    velX *= WALL_BOUNCE;
  }

  // Move Y second. If it hits a wall, cancel/damp Y only.
  float newY = ballY + velY;
  if (!collidesWithAnyWall(ballX, newY)) {
    ballY = newY;
  } else {
    velY *= WALL_BOUNCE;
  }

  // Extra safety clamp inside the world.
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
    Serial.println("FINISH reached!");
  }
}

void setup() {
  Serial.begin(115200);   // USB debug
  Serial1.begin(9600);    // TX to Uno D8

  delay(1000);

  if (!IMU.begin()) {
    Serial.println("IMU failed to start!");
    while (1) {}
  }

  Serial.println("Nano IMU ball sender started: wall collision ON.");
  calibrateNeutral();

  resetBall();
  sendBall();
}

void loop() {
  updatePhysics();
  sendBall();
  delay(SEND_DELAY_MS);
}
