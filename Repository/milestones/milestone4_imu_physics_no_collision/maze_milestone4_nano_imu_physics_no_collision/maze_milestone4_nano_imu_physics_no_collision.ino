// Milestone 4: Nano IMU physics without internal maze wall collision.
//
// Purpose:
//   This sketch proves that the Nano 33 BLE Rev2 can read IMU acceleration,
//   calibrate a neutral handheld position, convert tilt into ball velocity,
//   and send live ball coordinates to the Uno display controller.
//
// What this milestone tests:
//   - IMU reading from Arduino_BMI270_BMM150
//   - neutral calibration using averaged acceleration samples
//   - tilt-based velocity/friction/max-speed tuning
//   - Nano-to-Uno serial communication using B,x,y,state messages
//   - free movement inside the 384 x 128 virtual world border
//
// Note:
//   This milestone intentionally does NOT include internal wall collision.
//   That makes it easier to tune IMU direction, sensitivity, friction, and
//   max velocity before adding maze constraints.

// Nano 33 BLE Rev2 IMU ball sender for CMPE 3815 maze
// Milestone 4A: IMU controls ball position, NO internal wall collision yet.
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

// Tuning constants. These are meant to be adjusted.
// If the ball moves too slowly, raise sensitivity.
// If it is too slippery, lower friction.
// Tuned gameplay constants. These control how the tilt feels in-hand.
const float sensitivity = 0.60; // So far, happy with 4 these values
const float friction    = 0.95;
const float maxVel      = 2.0;
const int SEND_DELAY_MS = 40;  // 50 is 20 Hz

// Axis signs. Flip these if the ball moves opposite of expected.
const float SIGN_X = -1.0;
const float SIGN_Y = 1.0;

byte state = 0; // 0 = playing, 1 = won, 2 = reset/hole later

// Wait for a fresh IMU acceleration sample before using ax/ay/az.
void readAccelerationBlocking() {
  // Wait until a new acceleration reading is available.
  // This avoids calibrating from stale zeros.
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
  Serial.print(" | ax=");
  Serial.print(ax, 3);
  Serial.print(" ay=");
  Serial.print(ay, 3);
  Serial.print(" | vx=");
  Serial.print(velX, 2);
  Serial.print(" vy=");
  Serial.println(velY, 2);
}

// Main game physics update: read IMU, apply tilt, handle collision/state.
void updatePhysics() {
  readAccelerationBlocking();

  // Use acceleration relative to the startup/neutral handheld position.
  // Depending on how the Nano is mounted, X/Y may need swapping or sign flips.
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

  ballX += velX;
  ballY += velY;

  // Boundary collision only. Internal maze wall collision comes later.
  if (ballX < BALL_R) {
    ballX = BALL_R;
    velX *= -0.25;
  }
  if (ballX > WORLD_W - 1 - BALL_R) {
    ballX = WORLD_W - 1 - BALL_R;
    velX *= -0.25;
  }
  if (ballY < BALL_R) {
    ballY = BALL_R;
    velY *= -0.25;
  }
  if (ballY > WORLD_H - 1 - BALL_R) {
    ballY = WORLD_H - 1 - BALL_R;
    velY *= -0.25;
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

  Serial.println("Nano IMU ball sender started.");
  calibrateNeutral();

  ballX = START_X;
  ballY = START_Y;
  velX = 0.0;
  velY = 0.0;
  sendBall();
}

void loop() {
  updatePhysics();
  sendBall();
  delay(SEND_DELAY_MS);
}
