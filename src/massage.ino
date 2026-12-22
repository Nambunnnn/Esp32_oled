static bool oledReady = false;
static char screenTitle[32] = "", screenBody[96] = "";

bool beginDisplay()
{
  Wire.beginTransmission(i2c_Address);
  oledReady = Wire.endTransmission() == 0 && _oled.begin(i2c_Address, false);
  if (oledReady) {
    _oled.setTextSize(1);
    _oled.setTextWrap(true);
    _oled.setTextColor(SH110X_WHITE);
  }
  return oledReady;
}

static void paintScreen()
{
  _oled.clearDisplay();
  _oled.setCursor(0, 0);
  _oled.print(screenTitle);
  _oled.drawFastHLine(0, 10, 128, SH110X_WHITE);
  _oled.setCursor(0, 16);
  _oled.print(screenBody);
  if (AngleDebug && gyroReady) {
    _oled.setCursor(56, 56);
    _oled.print(F("Yaw "));
    _oled.print(getCompassYaw(), 1);
  }
  _oled.display();
}

void showScreen(const char *title, const char *body)
{
  if (oledReady && (strcmp(screenTitle, title) || strcmp(screenBody, body))) {
    strlcpy(screenTitle, title, sizeof(screenTitle));
    strlcpy(screenBody, body, sizeof(screenBody));
    paintScreen();
  }
}

void showAngleDebug(float yaw)
{
  static unsigned long lastUpdate = 0;
  if (AngleDebug && initialized && oledReady && millis() - lastUpdate >= 500) {
    lastUpdate = millis();
    paintScreen();
  }
}

const char *menuName(int item)
{
  static const char *const names[] = {
    "Choose with knob", "1  Read sensors", "2  Green / cube", "3  Encoder debug",
    "4  Color route", "5  Turn right 70 deg", "6  Encoder run", "7  PID line stop",
    "8  Left turn", "9  Right turn", "10 Main program", "11 Cube servo kick"
  };
  return names[constrain(item, 0, 11)];
}

void msg_MENU() { showScreen("67 robot", menuName(0)); }
void msg111() { showScreen("Menu", menuName(1)); }
void msg222() { showScreen("Menu", menuName(2)); }
void msg333()
{
  static unsigned long lastUpdate = 0;
  const unsigned long now = millis();
  if (now - lastUpdate < 100)
    return;
  lastUpdate = now;

  long m2Count, m4Count;
  readWheelEncoderCounts(m2Count, m4Count);
  char body[64];
  snprintf(body, sizeof(body), "M2 D2: %ld\nM4 D3: %ld\nTurn wheels to test",
           m2Count, m4Count);
  showScreen(menuName(3), body);
}
void msg444() { showScreen("Menu", menuName(4)); }
void msg555() { showScreen("Menu", menuName(5)); }
void msg666()
{
  long m2Count, m4Count;
  readWheelEncoderCounts(m2Count, m4Count);
  char body[64];
  snprintf(body, sizeof(body), "Avg %ld/%d\nM2 %ld\nM4 %ld\nSW1 to run",
           averageWheelEncoderCounts(m2Count, m4Count), ENCODER_COUNTS_PER_WHEEL_LAP, m2Count, m4Count);
  showScreen(menuName(6), body);
}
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
    Serial.println(screenBody);
  }
}
