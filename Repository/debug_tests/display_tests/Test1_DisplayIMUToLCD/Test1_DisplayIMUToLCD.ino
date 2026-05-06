/*
  Test1_DisplayIMUToLCD.ino

  Purpose:
    Early IMU + display debug test. This sketch reads acceleration from the
    Nano 33 BLE Rev2 onboard IMU and displays compact values on a 16x2 I2C LCD.
    It was used before the final six-OLED maze to prove that IMU readings could
    be displayed live on an external screen.

  Hardware:
    - Arduino Nano 33 BLE Rev2
    - I2C LCD using LiquidCrystal_I2C
    - LCD address usually 0x27 or 0x3F

  Notes:
    - This is NOT the final display system.
    - The LCD is only 16 characters wide, so the displayed values are shortened.
*/

#include <Arduino_BMI270_BMM150.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// Most common I2C LCD addresses are 0x27 and 0x3F.
// If the LCD lights up but does not show text, try changing this address.
LiquidCrystal_I2C lcd(0x27, 16, 2);

void setup() {
  Serial.begin(9600);

  // Initialize the LCD and turn on its backlight.
  lcd.init();
  lcd.backlight();

  lcd.setCursor(0, 0);
  lcd.print("Starting IMU");

  // Start the Nano's built-in IMU.
  if (!IMU.begin()) {
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("IMU failed");
    Serial.println("Failed to initialize IMU!");

    // Stop here if the sensor is unavailable.
    while (1);
  }

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("IMU ready");
  delay(1000);
  lcd.clear();
}

void loop() {
  float ax, ay, az;

  // Only read when the IMU reports a fresh acceleration sample.
  if (IMU.accelerationAvailable()) {
    IMU.readAcceleration(ax, ay, az);

    // Also print to USB Serial so the raw readings can be checked.
    Serial.print("Ax: ");
    Serial.print(ax, 3);
    Serial.print(" Ay: ");
    Serial.print(ay, 3);
    Serial.print(" Az: ");
    Serial.println(az, 3);

    // Clear and rewrite the 16x2 LCD. This is slow but acceptable for a
    // simple debugging test.
    lcd.clear();

    lcd.setCursor(0, 0);
    lcd.print("X:");
    lcd.print(ax, 2);
    lcd.print(" Y:");
    lcd.print(ay, 2);

    lcd.setCursor(0, 1);
    lcd.print("Z:");
    lcd.print(az, 2);
    lcd.print(" g");

    delay(250);
  }
}
