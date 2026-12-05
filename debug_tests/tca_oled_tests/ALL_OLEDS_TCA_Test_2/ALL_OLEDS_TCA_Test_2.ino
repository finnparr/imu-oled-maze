/*
  ALL_OLEDS_TCA_Test_2.ino

  Purpose:
    Simple one-time display test for all eight possible TCA9548A channels.
    The sketch selects each channel, initializes the SSD1306 OLED at 0x3C, and
    writes the channel number to the screen.

  What this test proved:
    - The Uno could communicate with the TCA at 0x70.
    - Each selected TCA channel could pass full OLED initialization/display data.
    - The physical channel wiring matched the channel numbers on the display.

  Important debugging note:
    Passing an I2C scanner is not enough. This test is more demanding because
    it performs a full SSD1306 begin() and display update.
*/

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
#define OLED_RESET -1
#define TCA_ADDR 0x70

// One shared display object is reused for whichever OLED is currently selected.
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void tcaSelect(byte ch) {
  // Select one TCA downstream channel. Multiple same-address OLEDs can be used
  // because only one channel is active at a time.
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
  delay(10);
}

void drawChannel(byte ch) {
  tcaSelect(ch);

  // Initialize the OLED that is currently connected through the selected TCA channel.
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.print(F("FAIL ch "));
    Serial.println(ch);
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setTextWrap(false);

  display.setCursor(0, 0);
  display.print(F("CH "));
  display.print(ch);

  display.setTextSize(1);
  display.setCursor(0, 30);
  display.print(F("TCA test"));

  display.setCursor(0, 45);
  display.print(F("Addr 0x3C"));

  display.display();

  Serial.print(F("OK ch "));
  Serial.println(ch);

  delay(300);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000);

  delay(2000);

  Serial.println(F("Simple TCA OLED test"));

  // Verify that the multiplexer itself is responding before testing channels.
  Wire.beginTransmission(TCA_ADDR);
  byte err = Wire.endTransmission();

  if (err == 0) {
    Serial.println(F("TCA found"));
  } else {
    Serial.println(F("TCA NOT found"));
  }

  delay(500);

  // Try every possible TCA channel, even if only six were used in the final project.
  for (byte ch = 0; ch < 8; ch++) {
    drawChannel(ch);
  }

  Serial.println(F("Done"));
}

void loop() {
  // One-shot display test. Reset the Uno to run again.
}
