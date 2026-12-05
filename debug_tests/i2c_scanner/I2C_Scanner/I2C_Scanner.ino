/*
  I2C_Scanner.ino

  Purpose:
    Basic I2C bus scanner used during early hardware debugging.
    This sketch checks every valid 7-bit I2C address and prints any
    devices that acknowledge. It was used to confirm whether the Arduino
    could see devices such as the TCA9548A multiplexer at 0x70, OLEDs at
    0x3C, or I2C LCDs at addresses such as 0x27/0x3F.

  Notes:
    - A device appearing in this scanner only proves that it ACKs its address.
      It does NOT prove that the device can reliably complete longer transfers
      like a full SSD1306 OLED screen update.
    - This test was useful as a first pass before running more demanding
      display-specific tests.
*/

#include <Wire.h>

void setup() {
  Serial.begin(115200);

  // On native-USB boards this waits for the Serial Monitor to open.
  // On an Uno this line does not hurt, but it is mainly useful on boards
  // like the Nano 33 BLE Rev2.
  while (!Serial) {}

  Serial.println("\nI2C Scanner");

  // Initialize the hardware I2C bus. On an Uno this uses A4/A5.
  Wire.begin();
  delay(100);
}

void loop() {
  byte error;
  byte address;
  int nDevices = 0;

  Serial.println("Scanning...");

  // Valid 7-bit I2C addresses are 1 through 126.
  for (address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    error = Wire.endTransmission();

    // error == 0 means a device acknowledged this address.
    if (error == 0) {
      Serial.print("I2C device found at address 0x");
      if (address < 16) Serial.print("0");
      Serial.println(address, HEX);
      nDevices++;
    }
  }

  if (nDevices == 0) {
    Serial.println("No I2C devices found\n");
  } else {
    Serial.println("Done\n");
  }

  // Scan repeatedly so wiring changes can be tested without re-uploading.
  delay(2000);
}
