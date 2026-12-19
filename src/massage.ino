#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static bool oledReady = false;
static bool angleOverlayVisible = false;
static uint8_t angleOverlayBackground[72];
static const size_t ANGLE_OVERLAY_BUFFER_OFFSET = 7 * 128 + 56;

bool beginDisplay()
{
  for (uint8_t address : Board::oledAddresses) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      oledReady = oled.begin(SSD1306_SWITCHCAPVCC, address, true, false);
      if (oledReady) {
        oled.setTextSize(1);
        oled.setTextColor(SSD1306_WHITE);
        oled.setTextWrap(true);
      }
      break;
    }
  }
  return oledReady;
}

static void renderScreen(const char *title, const char *body, uint32_t clockHz)
{
  static char lastTitle[32] = "", lastBody[96] = "";
  if (oledReady && (strcmp(lastTitle, title) || strcmp(lastBody, body)) && selectI2cPins(Board::sda)) {
    strlcpy(lastTitle, title, sizeof(lastTitle));
    strlcpy(lastBody, body, sizeof(lastBody));
    angleOverlayVisible = false;
    Wire.setClock(clockHz);
    oled.clearDisplay();
    oled.setCursor(0, 0);
    oled.println(title);
    oled.drawFastHLine(0, 10, 128, SSD1306_WHITE);
    oled.setCursor(0, 16);
    oled.print(body);
    oled.display();
    Wire.setClock(100000);
  }
}

void showScreen(const char *title, const char *body)
{
  renderScreen(title, body, 100000);
}

void showAngleDebug(float yaw)
{
  static unsigned long lastUpdate = 0;
  if (!AngleDebug)
  {
    if (angleOverlayVisible && oledReady && selectI2cPins(Board::sda))
    {
      Wire.setClock(400000);
      memcpy(oled.getBuffer() + ANGLE_OVERLAY_BUFFER_OFFSET,
             angleOverlayBackground, sizeof(angleOverlayBackground));
      oled.display();
      Wire.setClock(100000);
      angleOverlayVisible = false;
    }
    return;
  }

  if (!initialized || !oledReady || millis() - lastUpdate < 500 ||
      !selectI2cPins(Board::sda))
    return;

  const long yawTenths = lroundf(yaw * 10.0f);
  const long yawMagnitude = labs(yawTenths);
  const char *yawSign = yawTenths < 0 ? "-" : "+";
  char value[20];
  snprintf(value, sizeof(value), "Yaw %s%ld.%ld",
           yawSign, yawMagnitude / 10, yawMagnitude % 10);
  if (!angleOverlayVisible)
    memcpy(angleOverlayBackground, oled.getBuffer() + ANGLE_OVERLAY_BUFFER_OFFSET,
           sizeof(angleOverlayBackground));
  Wire.setClock(400000);
  oled.fillRect(56, 56, 72, 8, SSD1306_BLACK);
  oled.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
  oled.setCursor(56, 56);
  oled.print(value);
  oled.display();
  oled.setTextColor(SSD1306_WHITE);
  Wire.setClock(100000);
  angleOverlayVisible = true;
  lastUpdate = millis();
}

const char *menuName(int item)
{
  static const char *const names[] = {
    "Choose with knob", "1  Read sensors", "2  Green / cube", "3  Left / back stop",
    "4  Color route", "5  Compass right", "6  Encoder run", "7  PID line stop",
    "8  Left turn", "9  Right turn", "10 Main program", "11 Cube servo kick"
  };
  return names[constrain(item, 0, 11)];
}

void msg_MENU() { showScreen("67 robot", menuName(0)); }
void msg111() { showScreen("Menu", menuName(1)); }
void msg222() { showScreen("Menu", menuName(2)); }
void msg333() { showScreen("Menu", menuName(3)); }
void msg444() { showScreen("Menu", menuName(4)); }
void msg555() { showScreen("Menu", menuName(5)); }
void msg666() { showScreen("Menu", menuName(6)); }
void msg777() { showScreen("Menu", menuName(7)); }
void msg888() { showScreen("Menu", menuName(8)); }
void msg999() { showScreen("Menu", menuName(9)); }
void msg10() { showScreen("Menu", menuName(10)); }
void msg1() { showScreen("Ready", "Press SW1"); }

static void formatSensor(char *text, size_t size, int number, int reading)
{
  if (reading < 0) snprintf(text, size, "P%d unassigned", number);
  else snprintf(text, size, "P%d %d", number, reading);
}

static void displaySensors(int first, int last)
{
  const int readings[] = {port1, port2, port3, port4};
  char text[80] = "";
  for (int i = first; i <= last; ++i) {
    char line[20];
    formatSensor(line, sizeof(line), i, readings[i - 1]);
    strlcat(text, line, sizeof(text));
    strlcat(text, "\n", sizeof(text));
  }
  showScreen("Line sensors", text);
}

void msg2() { displaySensors(1, 2); }
void msg3() { displaySensors(3, 4); }

void msg_count()
{
  for (int count = 1; count >= 0; --count) {
    showScreen("Countdown", count ? "1" : "0");
    delay(1040);
  }
}

void readport_matrix()
{
  static unsigned long lastSample = 0;
  if (millis() - lastSample >= 150) {
    lastSample = millis();
    readport();
    displaySensors(1, 4);
    Serial.printf("P1=%d P2=%d P3=%d P4=%d (-1 unassigned)\n", port1, port2, port3, port4);
  }
}
