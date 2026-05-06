// CMPE 3815 -- 6-OLED rolling-ball maze
// Milestone 3: Nano fake ball sender.
//
// Purpose of this milestone:
//   This sketch does NOT use the IMU yet. Instead, it sends fake ball
//   coordinates to the Uno so the display/serial pipeline can be tested
//   before adding real sensor physics.
//
// What this proves:
//   1. The Nano can send serial messages to the Uno.
//   2. The Uno can parse B,x,y,state messages.
//   3. The Uno can draw a moving ball on the six-screen virtual maze.
//   4. The ball can cross between OLED screens before any IMU code is added.
//
// Wiring:
//   Nano TX / Serial1 TX -> Uno D8
//   Nano GND             -> common ground
//
// Serial message format sent to the Uno:
//   B,x,y,state\n
//
// Example:
//   B,143,82,0
//
// state values in this milestone:
//   0 = normal/play
//   1 = fake win marker near the top-right side

// Full virtual maze size. Six 128x64 OLEDs form a 384x128 world.
const int WORLD_W = 384;
const int WORLD_H = 128;

// Fake ball starts at the same location as the maze start marker.
// Later milestones replace these fake coordinates with IMU-based physics.
int ballX = 15;
int ballY = 115;
int state = 0;

// The fake path is broken into legs so the ball travels around the display.
// This intentionally forces screen crossings, which were the risky part of
// this milestone.
byte leg = 0;

void setup() {
  Serial.begin(115200);   // USB debug output to the Arduino Serial Monitor
  Serial1.begin(9600);    // Hardware UART from Nano TX to Uno D8

  delay(1000);
  Serial.println("Nano fake ball sender started.");
}

void sendBall() {
  // Send compact message to the Uno. The Uno only needs the world-coordinate
  // ball position and the current state value.
  Serial1.print("B,");
  Serial1.print(ballX);
  Serial1.print(',');
  Serial1.print(ballY);
  Serial1.print(',');
  Serial1.println(state);

  // Echo the same information to USB serial for debugging. This makes it easy
  // to confirm that the Nano is sending even if the Uno display is not updating.
  Serial.print("Sent B,");
  Serial.print(ballX);
  Serial.print(',');
  Serial.print(ballY);
  Serial.print(',');
  Serial.println(state);
}

void loop() {
  // Move along a simple rectangular path:
  //   1. bottom-left -> bottom-right
  //   2. bottom-right -> top-right
  //   3. top-right -> top-left
  //   4. top-left -> bottom-left/start
  //
  // This path is not meant to solve the maze. It is a display and serial test.
  switch (leg) {
    case 0: // Move right across the bottom row.
      ballX += 4;
      if (ballX >= 360) leg = 1;
      break;

    case 1: // Move up into the top-right region near the finish.
      ballY -= 4;
      if (ballY <= 15) {
        ballY = 15;
        state = 1; // briefly show fake win state near the finish side
        leg = 2;
      }
      break;

    case 2: // Move left across the top row.
      ballX -= 4;
      state = 0; // return to normal state after the fake win marker
      if (ballX <= 15) leg = 3;
      break;

    case 3: // Move down and return to the start point.
      ballY += 4;
      if (ballY >= 115) {
        ballY = 115;
        ballX = 15;
        leg = 0;
      }
      break;
  }

  // Clamp the fake ball so bad coordinates are never sent to the Uno.
  // This protects the display renderer from out-of-bounds test values.
  if (ballX < 0) ballX = 0;
  if (ballX >= WORLD_W) ballX = WORLD_W - 1;
  if (ballY < 0) ballY = 0;
  if (ballY >= WORLD_H) ballY = WORLD_H - 1;

  sendBall();

  // 50 ms gives about 20 updates/second. This was fast enough to test motion
  // while still being stable for the Uno/OLED display pipeline.
  delay(50);
}
