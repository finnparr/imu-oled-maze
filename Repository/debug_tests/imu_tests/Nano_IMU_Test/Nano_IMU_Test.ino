/*
  Nano_IMU_Test.ino

  Purpose:
    Nano-side IMU sender used to validate that the Nano 33 BLE Rev2 could read
    its onboard IMU and transmit orientation-related values to the Uno. This was
    an intermediate step before the final game physics.

  What it sends:
    I,roll,pitch,heading

  Important notes:
    - Roll and pitch are rough accelerometer-based estimates.
    - Heading comes from the magnetometer and is unreliable indoors near metal.
    - The final game did NOT rely on heading. It used acceleration deltas from a
      calibrated neutral position instead.

  Wiring:
    Nano Serial1 TX -> Uno D8
    Nano GND        -> common ground
*/

#include <Arduino_BMI270_BMM150.h>

float ax, ay, az;
float mx, my, mz;

float rollDeg = 0.0;
float pitchDeg = 0.0;
float headingDeg = 0.0;

void setup() {
  Serial.begin(115200);   // USB debug to the Serial Monitor
  Serial1.begin(9600);    // Hardware UART TX to the Uno receiver

  delay(1000);

  if (!IMU.begin()) {
    Serial.println("IMU failed to start!");
    while (1) {}
  }

  Serial.println("Nano IMU sender started.");
}

void loop() {
  if (IMU.accelerationAvailable()) {
    IMU.readAcceleration(ax, ay, az);

    // Basic accelerometer-based tilt estimates. These are useful for debugging
    // but not ideal as final game controls because absolute angle conventions
    // depend on how the board is physically mounted.
    rollDeg = atan2(ay, az) * 180.0 / PI;
    pitchDeg = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
  }

  if (IMU.magneticFieldAvailable()) {
    IMU.readMagneticField(mx, my, mz);

    // Basic magnetometer heading. This is easily distorted indoors by metal,
    // wires, batteries, and nearby electronics.
    headingDeg = atan2(my, mx) * 180.0 / PI;

    if (headingDeg < 0) {
      headingDeg += 360.0;
    }
  }

  // Send compact CSV line to Uno:
  // I,roll,pitch,heading
  Serial1.print("I,");
  Serial1.print(rollDeg, 1);
  Serial1.print(",");
  Serial1.print(pitchDeg, 1);
  Serial1.print(",");
  Serial1.println(headingDeg, 1);

  // Also print to USB for validating the raw behavior of the Nano alone.
  Serial.print("Roll: ");
  Serial.print(rollDeg, 1);
  Serial.print("  Pitch: ");
  Serial.print(pitchDeg, 1);
  Serial.print("  Heading: ");
  Serial.println(headingDeg, 1);

  delay(100);
}
