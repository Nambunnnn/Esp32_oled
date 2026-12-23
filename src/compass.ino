static bool beginGyro()
{
  const uint8_t addresses[] = {0x68, 0x69};
  for (uint8_t addr : addresses) {
    mpu.setAddress(addr);
    Wire.beginTransmission(addr);
    Wire.write(0x75); // WHO_AM_I
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(addr, (uint8_t)1) != 1)
      continue;
    const int id = Wire.read();
    if (id == 0x68 || id == 0x70) {
      return mpu.begin(1) == 0 &&
             mpu.readData(MPU6050_GYRO_CONFIG_REGISTER) == 0x08;
    }
  }
  return false;
}

static float gyroBias = 0.0f;
static float compassYaw = 0.0f;
static float compassRate = 0.0f;
static unsigned long lastCompassSample = 0;
static bool compassHasSample = false;
static const unsigned long COMPASS_SAMPLE_LIMIT_US = 60000UL;

static bool readGyroZ(float &rate)
{
  if (!gyroReady)
    return false;
  const uint8_t address = mpu.getAddress();
  Wire.beginTransmission(address);
  Wire.write(MPU6050_GYRO_OUT_REGISTER + 4); // Two bytes for the Z-axis gyro.
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, (uint8_t)2) != 2)
    return false;

  const int high = Wire.read();
  const int low = Wire.read();
  if (high < 0 || low < 0)
    return false;
<<<<<<< HEAD
  const int16_t raw = (int16_t)((high << 8) | low);
  if (raw == INT16_MIN || raw == INT16_MAX)
    return false;
  rate = raw / GYRO_LSB_PER_DPS;
=======
  const int16_t raw = (int16_t)(((uint16_t)high << 8) | (uint16_t)low);
  rate = raw / 65.5f; // MPU6050 set to +/-500 degrees per second in setup.
>>>>>>> transfer
  return true;
}

// Use idle gyro samples to follow slow bias changes without delaying a move.
static void trackStationaryGyroBias(float rawRate, unsigned long now)
{
  static unsigned long lastCheck = 0, stillSince = 0;
  static long lastLeft = 0, lastRight = 0;
  const unsigned long elapsed = now - lastCheck;
  if (lastCommand[0] || lastCommand[1])
  {
    stillSince = lastCheck = now;
    return;
  }
  if (elapsed < 4000)
    return;

  long left, right;
  readWheelEncoderCounts(left, right);
  if (elapsed > COMPASS_SAMPLE_LIMIT_US || left != lastLeft || right != lastRight)
    stillSince = now;
  else if (now - stillSince >= 160000)
    gyroBias += elapsed / (300000.0f + elapsed) * (rawRate - gyroBias);
  lastLeft = left;
  lastRight = right;
  lastCheck = now;
}

static bool sampleCompass()
{
  float rate;
  if (!readGyroZ(rate))
    return false;

  const unsigned long now = micros();
  const unsigned long elapsed = now - lastCompassSample;
  if (isfinite(routeTargetYaw) && compassHasSample && elapsed > COMPASS_SAMPLE_LIMIT_US)
    return false;
  trackStationaryGyroBias(rate, now);
  rate -= gyroBias;
  // A single new reading cannot tell us how the robot moved during a long gap.
  if (compassHasSample && elapsed <= COMPASS_SAMPLE_LIMIT_US)
    compassYaw += (compassRate + rate) * 0.5f * (elapsed * 0.000001f);

  compassRate = rate;
  lastCompassSample = now;
  compassHasSample = true;
  return true;
}

bool updateCompass()
{
  const bool sampled = sampleCompass();
  if (sampled && !isfinite(routeTargetYaw))
  {
    showAngleDebug(compassYaw);
  }
  return sampled;
}

bool compassSampleIsRecent()
{
  return compassHasSample && micros() - lastCompassSample <= COMPASS_SAMPLE_LIMIT_US;
}

float getCompassYaw()
{
  return compassYaw;
}

float getCompassRate()
{
  return compassRate;
}

bool zeroYaw()
{
  compassYaw = 0.0f;
  lastTurnErrorYaw = 0.0f;
  compassHasSample = false;
<<<<<<< HEAD
  return sampleCompass();
}

bool calibrateYaw()
{
  gyroBias = mpu.getGyroZoffset();
  return zeroYaw();
=======
  sampleCompass();
>>>>>>> transfer
}

///////////////////////////////////////////////////////////////////////////////////////////////

void runcompass(int wheel_pulse)
{
  resetWheelEncoderCounts();
  if (!sampleCompass()) abortMotion("Gyro read failed");
  yawAngle1 = getCompassYaw();
  long left = 0, right = 0;
  while (left < wheel_pulse && right < wheel_pulse) {
    if (!sampleCompass()) abortMotion("Gyro read failed");
    direct_degree = 1000 + (getCompassYaw() - yawAngle1);
    if (direct_degree > 1001) runfd(50, 0);
    else if (direct_degree < 999) runfd(0, 50);
    else runfd(50, 50);
    delay(1);
    readWheelEncoderCounts(left, right);
  }
  ao();
}

void testcompass()
{
  ao();
  resetWheelEncoderCounts();
  if (!updateCompass()) abortMotion("Gyro read failed");
  yawAngle1 = getCompassYaw();
  unsigned long lastDisplay = millis() - 150;
  while (sw1() == HIGH) {
    if (!updateCompass()) abortMotion("Gyro read failed");
    direct_degree = 500 + (getCompassYaw() - yawAngle1);
    if (millis() - lastDisplay >= 150) {
      char value[20];
      snprintf(value, sizeof(value), "%d", direct_degree);
      showScreen("Compass", value);
      Serial.println(value);
      lastDisplay = millis();
    }
    delay(1);
  }
}

void turncompass_RR(float targetAngle)
{
<<<<<<< HEAD
  turnGyroDegrees(fabsf(targetAngle), targetAngle > 0);
=======
  turnDegrees(fabsf(targetAngle), targetAngle > 0);
>>>>>>> transfer
}

void turncompass_LL(float targetAngle)
{
<<<<<<< HEAD
  turnGyroDegrees(fabsf(targetAngle), targetAngle < 0);
=======
  turnDegrees(fabsf(targetAngle), targetAngle < 0);
>>>>>>> transfer
}

void turn_RR_compass(int turn_degree) //   เลี้ยว ขวา โดยใช้เข็มทิศ แบบละเอียด 2 ขั้นตอน
{                                     // turn_degree  = ค่ามุมที่ต้องการเลี้ยว
  const int INITIAL_SPEED = 50;       // 50  95
  const int FINE_TUNE_SPEED = 35;     // 35  50
  const float COARSE_TOLERANCE = 4.0; // const float COARSE_TOLERANCE = 5.0; มุมเผื่อค่าผิดพลาดอย่างหยาบ
  const float FINE_TOLERANCE = 1.0;
  const int BASE_ANGLE = 500;

  ao();       // หยุดมอเตอร์ก่อนเริ่มการเลี้ยว
  delay(100); // รอให้หุ่นยนต์หยุดนิ่งสนิท

  if (!sampleCompass()) abortMotion("Gyro read failed");
  float yawAngle1 = getCompassYaw(); // เก็บค่ามุมก่อนหมุน
  float targetAngle = turn_degree;
  const unsigned long startedAt = millis();
  const unsigned long timeout = (unsigned long)max(3000.0f, fabsf(targetAngle - BASE_ANGLE) * 100.0f);

  // ฟังก์ชันคำนวณความต่างของมุม
  auto getDeltaAngle = [&]()
  {
    if (millis() - startedAt >= timeout) abortMotion("Gyro turn timed out");
    if (!sampleCompass()) abortMotion("Gyro read failed");
    float currentAngle = getCompassYaw(); // อัพเดทค่ามุมปัจจุบัน
    return BASE_ANGLE + (currentAngle - yawAngle1);
  };

  // Phase 1: การเลี้ยวหยาบ
  while (true)
  {
    float currentDelta = getDeltaAngle();

    if (currentDelta > (targetAngle + COARSE_TOLERANCE))
    {
      runfd(INITIAL_SPEED, -INITIAL_SPEED);
    }
    else
    {
      ao();
      break;
    }

    readport(); // อ่านค่าพอร์ตต่างๆ
  }

  delay(100); // รอให้หุ่นยนต์หยุดนิ่ง

  // Phase 2: การปรับละเอียด
  int stabilityCounter = 0;
  const int STABILITY_THRESHOLD = 10;

  while (stabilityCounter < STABILITY_THRESHOLD)
  {
    float currentDelta = getDeltaAngle();

    if (currentDelta > (targetAngle + FINE_TOLERANCE))
    {
      runfd(FINE_TUNE_SPEED, -FINE_TUNE_SPEED);
      stabilityCounter = 0;
    }
    else if (currentDelta < (targetAngle - FINE_TOLERANCE))
    {
      runfd(-FINE_TUNE_SPEED, FINE_TUNE_SPEED);
      stabilityCounter = 0;
    }
    else
    {
      stabilityCounter++;
      ao();
    }

    readport();
  }

  ao(); // หยุดมอเตอร์เมื่อเสร็จสิ้น

} // end void

///////////////////////////////////////////////////////////////////////////////////

void turn_LL_compass(int turn_degree) //  เลี้ยว ซ้าย โดยใช้เข็มทิศ
{
  ao();

  const int INITIAL_SPEED = 50;       // 50  95
  const float COARSE_TOLERANCE = 4.0; // const float COARSE_TOLERANCE = 5.0; มุมเผื่อค่าผิดพลาดอย่างหยาบ
  const int BASE_ANGLE = 500;

  ao();       // หยุดมอเตอร์ก่อนเริ่มการเลี้ยว
  delay(100); // รอให้หุ่นยนต์หยุดนิ่งสนิท

  if (!sampleCompass()) abortMotion("Gyro read failed");
  float yawAngle1 = getCompassYaw(); // เก็บค่ามุมก่อนหมุน
  float targetAngle = turn_degree;
  const unsigned long startedAt = millis();
  const unsigned long timeout = (unsigned long)max(3000.0f, fabsf(targetAngle - BASE_ANGLE) * 100.0f);

  // ฟังก์ชันคำนวณความต่างของมุม
  auto getDeltaAngle = [&]()
  {
    if (millis() - startedAt >= timeout) abortMotion("Gyro turn timed out");
    if (!sampleCompass()) abortMotion("Gyro read failed");
    float currentAngle = getCompassYaw(); // อัพเดทค่ามุมปัจจุบัน
    return BASE_ANGLE + (currentAngle - yawAngle1);
  };

  // Phase 1: การเลี้ยวหยาบ
  while (true)
  {
    float currentDelta = getDeltaAngle();

    if (currentDelta < (targetAngle - COARSE_TOLERANCE))
    {
      runfd(-INITIAL_SPEED, INITIAL_SPEED);
    }
    else
    {
      ao();
      break;
    }

    readport(); // อ่านค่าพอร์ตต่างๆ
  }

  delay(100); // รอให้หุ่นยนต์หยุดนิ่ง

  ao();

} // end void

///////////////////////////////////////////////////////////////////////////////////
