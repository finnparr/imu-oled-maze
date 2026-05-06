/*
  Uno_IMU_Test.ino

  Purpose:
    Uno-side receiver/display test for live IMU values from the Nano. The Nano
    sends lines in the format I,roll,pitch,heading over Serial1 TX, and the Uno
    receives them on D8 using SoftwareSerial. The Uno then displays the values
    on six OLEDs through the TCA9548A multiplexer.

  Why this was important:
    This was the first integrated proof that the Nano could act as the sensing
    board while the Uno acted as the display controller. It confirmed:
      - Nano-to-Uno serial communication worked.
      - The Uno could update six OLEDs through the TCA.
      - IMU data could be shown live on the final display hardware.

  Wiring:
    Nano TX / Serial1 TX -> Uno D8
    Nano GND             -> common ground
    Uno A4/SDA           -> TCA SDA
    Uno A5/SCL           -> TCA SCL
*/

#include <Wire.h>
#include <SoftwareSerial.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C
#define OLED_RESET -1
#define TCA_ADDR 0x70

// Nano TX -> Uno D8.
// D9 is unused but required as the transmit pin argument for SoftwareSerial.
SoftwareSerial nanoSerial(8, 9);

// One shared display buffer is reused for every OLED channel.
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// This debug version used TCA channels 0-5 for the six-screen setup.
const byte screenChannels[] = {0, 1, 2, 3, 4, 5};
const byte numScreens = sizeof(screenChannels) / sizeof(screenChannels[0]);

float rollDeg = 0.0;
float pitchDeg = 0.0;
float headingDeg = 0.0;

// Incoming serial line buffer for messages like: I,12.3,-4.5,180.0
char lineBuffer[40];
byte lineIndex = 0;
bool haveData = false;

void tcaOff() {
  Wire.beginTransmission(TCA_ADDR);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(2);
}

void tcaSelect(byte ch) {
  // Disable all channels first, then enable exactly one selected OLED.
  tcaOff();

  Wire.beginTransmission(TCA_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();

  delay(5);
}

bool oledPresent() {
  Wire.beginTransmission(OLED_ADDR);
  return Wire.endTransmission() == 0;
}

void initScreen(byte ch) {
  tcaSelect(ch);

  if (!oledPresent()) {
    Serial.print(F("No OLED on ch "));
    Serial.println(ch);
    tcaOff();
    return;
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.print(F("Begin fail ch "));
    Serial.println(ch);
    tcaOff();
    return;
  }

  // Lower contrast to reduce current draw while multiple OLEDs are powered.
  display.ssd1306_command(SSD1306_SETCONTRAST);
  display.ssd1306_command(0x50);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.print(F("CH "));
  display.print(ch);

  display.setTextSize(1);
  display.setCursor(0, 30);
  display.print(F("Waiting IMU..."));

  display.display();

  Serial.print(F("Init ch "));
  Serial.println(ch);

  tcaOff();
}

void drawIMUOnScreen(byte ch) {
  tcaSelect(ch);

  if (!oledPresent()) {
    Serial.print(F("No OLED on ch "));
    Serial.println(ch);
    tcaOff();
    return;
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextWrap(false);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("CH "));
  display.print(ch);
  display.print(F("  IMU LIVE"));

  if (!haveData) {
    display.setCursor(0, 24);
    display.print(F("Waiting for Nano"));
    display.display();
    tcaOff();
    return;
  }

  // Show the three received values on each OLED. This was not the final game UI;
  // it was a debugging display to prove the sensor/serial/display chain worked.
  display.setCursor(0, 16);
  display.print(F("Roll:  "));
  display.print(rollDeg, 1);

  display.setCursor(0, 30);
  display.print(F("Pitch: "));
  display.print(pitchDeg, 1);

  display.setCursor(0, 44);
  display.print(F("Head:  "));
  display.print(headingDeg, 1);
  display.print(F(" deg"));

  display.display();

  tcaOff();
}

void drawAllScreens() {
  for (byte i = 0; i < numScreens; i++) {
    drawIMUOnScreen(screenChannels[i]);
    delay(15);
  }
}

void handleLine(char *line) {
  // Expected format:
  // I,roll,pitch,heading
  if (line[0] != 'I' || line[1] != ',') {
    return;
  }

  char *token;

  token = strtok(line + 2, ",");
  if (token == NULL) return;
  rollDeg = atof(token);

  token = strtok(NULL, ",");
  if (token == NULL) return;
  pitchDeg = atof(token);

  token = strtok(NULL, ",");
  if (token == NULL) return;
  headingDeg = atof(token);

  haveData = true;

  Serial.print(F("Roll "));
  Serial.print(rollDeg, 1);
  Serial.print(F(" Pitch "));
  Serial.print(pitchDeg, 1);
  Serial.print(F(" Heading "));
  Serial.println(headingDeg, 1);

  // Redraw all screens whenever a complete IMU line arrives.
  // This is acceptable for debugging but too slow for the final game, which later
  // redraws only ball-affected screens.
  drawAllScreens();
}

void readNanoSerial() {
  while (nanoSerial.available()) {
    char c = nanoSerial.read();

    if (c == '\n') {
      lineBuffer[lineIndex] = '\0';
      handleLine(lineBuffer);
      lineIndex = 0;
    } else if (c != '\r') {
      if (lineIndex < sizeof(lineBuffer) - 1) {
        lineBuffer[lineIndex++] = c;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  nanoSerial.begin(9600);

  Wire.begin();
  Wire.setClock(100000); // conservative speed for debugging reliability

  delay(2000);

  Serial.println(F("Uno 6-display IMU receiver"));

  // Confirm the TCA is present before trying to initialize OLEDs.
  Wire.beginTransmission(TCA_ADDR);
  byte err = Wire.endTransmission();

  if (err == 0) {
    Serial.println(F("TCA found"));
  } else {
    Serial.println(F("TCA NOT found"));
  }

  for (byte i = 0; i < numScreens; i++) {
    initScreen(screenChannels[i]);
    delay(150);
  }

  drawAllScreens();
}

void loop() {
  readNanoSerial();
}
