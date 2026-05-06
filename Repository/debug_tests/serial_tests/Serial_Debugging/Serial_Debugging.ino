/*
  Serial_Debugging.ino

  Purpose:
    TCA9548A channel scanner used during the difficult OLED/TCA debugging stage.
    This sketch disables all TCA channels, then enables each channel one at a
    time and scans the I2C bus. It helped determine which multiplexer channels
    actually had an OLED responding at 0x3C.

  Why this mattered:
    During the project, some channels were inconsistent because the TCA breakout
    header was not soldered and made unreliable contact. This scanner helped
    separate "device not present" problems from display-library problems.

  Expected results:
    - With all channels off: usually only the TCA at 0x70 should appear.
    - On a channel with an OLED: both 0x70 and 0x3C should appear.
*/

#include <Wire.h>

#define TCA_ADDR 0x70

void tcaOff() {
  // Disable every downstream TCA channel. This isolates the main bus.
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(20);
}

void tcaSelect(byte ch) {
  // Enable exactly one TCA channel using a bit mask.
  // Example: ch = 3 sends 00001000.
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
  delay(20);
}

void scanBus() {
  int count = 0;

  // Check every 7-bit I2C address for an acknowledgement.
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte err = Wire.endTransmission();

    if (err == 0) {
      Serial.print("  Found 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      count++;
    }
  }

  if (count == 0) Serial.println("  No devices found");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // 100 kHz was used for debugging because it is more forgiving than 400 kHz
  // when wires/header connections are questionable.
  Wire.setClock(100000);
  delay(1000);

  Serial.println("TEST: TCA off, then scan each channel");

  Serial.println("\nAll TCA channels OFF:");
  tcaOff();
  scanBus();

  // Step through all possible TCA channels and print visible devices.
  for (byte ch = 0; ch < 8; ch++) {
    Serial.print("\nChannel ");
    Serial.println(ch);
    tcaSelect(ch);
    scanBus();
    tcaOff();
  }

  Serial.println("\nDone");
}

void loop() {
  // One-shot scanner. Press reset to run again after changing wiring.
}
