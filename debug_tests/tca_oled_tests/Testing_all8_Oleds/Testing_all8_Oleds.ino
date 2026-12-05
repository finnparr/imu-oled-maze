/*
  Testing_all8_Oleds.ino

  Purpose:
    Repeated TCA/OLED display stress test. This sketch updates each TCA channel
    one at a time and displays a channel label plus a counter. It was used after
    the scanner tests to check whether OLED updates stayed reliable over time.

  Why this was useful:
    The project had a TCA header contact problem. A channel could sometimes ACK
    during a scanner test but fail during actual display updates. This repeated
    test made intermittent contacts easier to spot.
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

void tcaOff() {
  // Turn off all downstream channels so only one OLED is active at a time.
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(3);
}

void tcaSelect(byte ch) {
  tcaOff();

  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();

  delay(10);
}

bool oledPresent() {
  // Quick ACK check for the selected OLED address.
  Wire.beginTransmission(OLED_ADDR);
  return Wire.endTransmission() == 0;
}

void drawOnChannel(byte ch, int count) {
  tcaSelect(ch);

  if (!oledPresent()) {
    Serial.print(F("No OLED on channel "));
    Serial.println(ch);
    return;
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.print(F("Display begin failed on channel "));
    Serial.println(ch);
    return;
  }

  // Lower brightness/current draw for a multi-OLED setup.
  // This was useful while checking whether power draw affected stability.
  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(0x40);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.print(F("CH "));
  display.print(ch);

  display.setTextSize(1);
  display.setCursor(0, 28);
  display.print(F("TCA one-at-a-time"));

  display.setCursor(0, 42);
  display.print(F("No broadcast"));

  display.setCursor(0, 56);
  display.print(F("Count "));
  display.print(count);

  display.display();

  tcaOff();
}

void setup() {
  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(100000); // reliable first; later tests used 400000 for speed

  delay(2000);

  Serial.println(F("TCA intended-use 8 OLED test"));

  // Confirm the multiplexer itself is present.
  Wire.beginTransmission(TCA_ADDR);
  byte err = Wire.endTransmission();

  if (err == 0) {
    Serial.println(F("TCA found at 0x70"));
  } else {
    Serial.println(F("TCA NOT found"));
  }

  // Initial draw to every channel.
  for (byte ch = 0; ch < 8; ch++) {
    drawOnChannel(ch, 0);
    delay(150);
  }

  Serial.println(F("Initial draw done"));
}

void loop() {
  static int count = 1;

  // Repeatedly update every channel. Intermittent wiring/contact problems tend
  // to show up here as missing screens, stale text, or corrupted output.
  for (byte ch = 0; ch < 8; ch++) {
    drawOnChannel(ch, count);
    delay(30);
  }

  count++;
  delay(500);
}
