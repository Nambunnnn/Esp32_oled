#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Massmore SKU-1015 I2C port and the repository's SSD1306 example.
constexpr uint8_t kSdaPin = 21;
constexpr uint8_t kSclPin = 22;
constexpr uint8_t kScreenWidth = 128;
constexpr uint8_t kScreenHeight = 64;
// Connect the light sensor's analog output to Massmore IO7 / ESP32 GPIO35.
constexpr uint8_t kLightPin = 35;
constexpr uint8_t kSampleCount = 16;

Adafruit_SSD1306 display(kScreenWidth, kScreenHeight, &Wire, -1);
uint8_t oledAddress = 0;
bool displayReady = false;
uint16_t filteredValue = 0;
bool filterInitialized = false;

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("OLED light sensor on IO7/GPIO35 starting");
  Serial.println("I2C pins: SDA=GPIO21, SCL=GPIO22");

  Wire.begin(kSdaPin, kSclPin);
  pinMode(kLightPin, INPUT);
  Serial.println("Scanning I2C bus...");
  uint8_t count = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.printf("I2C device found at 0x%02X\n", address);
      ++count;
      if (address == 0x3C || address == 0x3D) {
        oledAddress = address;
      }
    }
  }
  Serial.printf("I2C device count: %u\n", count);

  if (oledAddress == 0) {
    Serial.println("No device at 0x3C or 0x3D; check OLED type and wiring.");
    return;
  }

  // Keep the GPIO21/22 bus selected by Wire.begin() above.
  displayReady = display.begin(SSD1306_SWITCHCAPVCC, oledAddress, true, false);
  if (!displayReady) {
    Serial.println("SSD1306 display buffer allocation failed.");
    return;
  }

  Serial.printf("SSD1306 commands sent to 0x%02X; check the panel for text.\n",
                oledAddress);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("LIGHT GPIO35 START");
  display.display();
  delay(1000);
}

void loop() {
  uint32_t sum = 0;
  uint16_t rawValue = 0;
  for (uint8_t i = 0; i < kSampleCount; ++i) {
    rawValue = analogRead(kLightPin);
    sum += rawValxue;
    delay(2);
  }
  const uint16_t averageValue = (sum + kSampleCount / 2) / kSampleCount;
  if (!filterInitialized) {
    filteredValue = averageValue;
    filterInitialized = true;
  } else {
    filteredValue = (3UL * filteredValue + averageValue + 2) / 4;
  }
  Serial.printf("GPIO35 raw=%u average=%u filtered=%u\n",
                rawValue, averageValue, filteredValue);

  if (displayReady) {
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("LIGHT IO7 / GPIO35");
    display.print("Raw: ");
    display.println(rawValue);
    display.print("Average: ");
    display.println(averageValue);
    display.print("Stable: ");
    display.println(filteredValue);
    display.display();
  }
  delay(500);
}
