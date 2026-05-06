/*
  Debugging_via_OLEDs_output.ino

  Purpose:
    Targeted OLED display test for only the TCA channels that were detected by
    the scanner at this stage of debugging. At the time, channels 0, 1, 2, 3,
    and 5 appeared reliable, while channels 4, 6, and 7 did not.

  Why this test existed:
    A scanner can show that an OLED acknowledges at 0x3C, but that does not prove
    the screen can initialize and receive a full display update. This sketch
    writes visible status text to the detected channels so the physical displays
    can be compared to the serial output.

  Result/lesson:
    This helped confirm that some failures were local channel/contact issues,
    not a general Uno, library, or OLED-address problem.
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
#define OLED_RESET -1
#define TCA_ADDR 0x70

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Channels that were currently detected by the scanner during this debug state.
const byte workingChannels[] = {0, 1, 2, 3, 5};
const byte numWorkingChannels = sizeof(workingChannels) / sizeof(workingChannels[0]);

void tcaOff() {
  // Disable every downstream channel before selecting the next one.
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(5);
}

void tcaSelect(byte ch) {
  // Select exactly one downstream TCA channel.
  tcaOff();

  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();

  delay(20);
}

bool oledPresentOnSelectedChannel() {
  // Quick check that an OLED at 0x3C is visible on the currently selected channel.
  Wire.beginTransmission(OLED_ADDR);
  byte err = Wire.endTransmission();
  return err == 0;
}

void drawChannelScreen(byte ch) {
  tcaSelect(ch);

  Serial.print(F("Drawing channel "));
  Serial.print(ch);
  Serial.print(F("... "));

  if (!oledPresentOnSelectedChannel()) {
    Serial.println(F("NO OLED"));
    return;
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println(F("BEGIN FAIL"));
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.print(F("CH "));
  display.print(ch);

  display.setTextSize(1);
  display.setCursor(0, 28);
  display.print(F("OLED FOUND"));

  display.setCursor(0, 42);
  display.print(F("Addr 0x3C"));

  display.setCursor(0, 56);
  display.print(F("TCA 0x70"));

  display.display();

  Serial.println(F("OK"));
}

void setup() {
  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(100000);

  delay(1500);

  Serial.println(F("Display test for detected TCA channels"));

  // Confirm that the TCA is visible on the main I2C bus.
  Wire.beginTransmission(TCA_ADDR);
  byte err = Wire.endTransmission();

  if (err == 0) {
    Serial.println(F("TCA found at 0x70"));
  } else {
    Serial.println(F("TCA NOT found at 0x70"));
  }

  // Draw only to channels that the scanner currently believed were working.
  for (byte i = 0; i < numWorkingChannels; i++) {
    drawChannelScreen(workingChannels[i]);
    delay(300);
  }

  tcaOff();

  Serial.println(F("Done"));
}

void loop() {
  // One-shot test. Press reset after changing wiring or TCA pressure/contact.
}
