static float gyroBias = 0.0f;
static float compassYaw = 0.0f;
static float compassRate = 0.0f;
static unsigned long lastCompassSample = 0;
static bool compassHasSample = false;
static const unsigned long COMPASS_SAMPLE_LIMIT_US = 60000UL;

static bool readGyroZ(float &rate)
{
  if (!selectI2cPins(gyroSda))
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
  const int16_t raw = (int16_t)((high << 8) | low);
  rate = raw / 65.5f; // MPU6050 set to +/-500 degrees per second in setup.
  return true;
}

static bool sampleCompass()
{
  float rate;
  if (!readGyroZ(rate))
    return false;

  const unsigned long now = micros();
  const unsigned long elapsed = now - lastCompassSample;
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
  if (sampled)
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

void calibrateYaw()
{
  static bool firstCalibration = true;
  if (firstCalibration)
  {
    gyroBias = mpu.getGyroZoffset();
    firstCalibration = false;
  }

  float total = 0.0f;
  float lowest = 500.0f;
  float highest = -500.0f;
  int samples = 0;
  long startLeft;
  long startRight;
  readWheelEncoderCounts(startLeft, startRight);
  for (int i = 0; i < 20; ++i)
  {
    float rate;
    if (readGyroZ(rate))
    {
      total += rate;
      lowest = fminf(lowest, rate);
      highest = fmaxf(highest, rate);
      ++samples;
    }
    delay(4);
  }

  long endLeft;
  long endRight;
  readWheelEncoderCounts(endLeft, endRight);
  // Keep the last offset if readings are missing or the robot is moving.
  if (samples >= 18 && startLeft == endLeft && startRight == endRight &&
      highest - lowest <= 2.0f && fabsf(total / samples - gyroBias) <= 2.0f)
    gyroBias = total / samples;
  else
    Serial.println("Gyro zero kept previous calibration");

  compassYaw = 0.0f;
  compassRate = 0.0f;
  compassHasSample = false;
  updateCompass();
}

///////////////////////////////////////////////////////////////////////////////////////////////

void runcompass(int wheel_pulse)
{
  requireEncoders();
  resetWheelEncoderCounts();
  if (!updateCompass()) abortMotion("Gyro read failed");
  yawAngle1 = getCompassYaw();
  long left = 0, right = 0;
  unsigned long lastProgress = millis();
  long lastTotal = 0;
  while (left < wheel_pulse && right < wheel_pulse) {
    if (!updateCompass()) abortMotion("Gyro read failed");
    direct_degree = 1000 + (getCompassYaw() - yawAngle1);
    if (direct_degree > 1001) runfd(50, 0);
    else if (direct_degree < 999) runfd(0, 50);
    else runfd(50, 51);
    delay(1);
    readWheelEncoderCounts(left, right);
    if (left + right != lastTotal) {
      lastTotal = left + right;
      lastProgress = millis();
    } else if (millis() - lastProgress >= ENCODER_STALL_MS) {
      abortMotion("Wheel encoder stalled");
    }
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

static void turnWithCompass(float target, bool turnRight)
{
  ao();
  if (target < 0.5f)
    return;

  if (!updateCompass())
    abortMotion("Gyro read failed before turn");

  const float startYaw = getCompassYaw();
  float previousAngle = 0.0f;
  unsigned long previousTimeUs = micros();
  const unsigned long turnStart = millis();
  const unsigned long timeoutMs = (unsigned long)max(3000.0f, target * 100.0f);

  while (millis() - turnStart < timeoutMs)
  {
    if (!updateCompass() || micros() - previousTimeUs > COMPASS_SAMPLE_LIMIT_US)
      abortMotion("Gyro signal lost during turn");

    const float angle = getCompassYaw() - startYaw;
    const float remaining = target - fabsf(angle);
    if (remaining <= 0.8f)
    {
      ao();
      return;
    }

    const unsigned long nowUs = micros();
    const float dt = constrain((nowUs - previousTimeUs) / 1000000.0f, 0.005f, 0.05f);
    const float turnRate = fabsf(angle - previousAngle) / dt;
    const int speed = (int)constrain(remaining * 2.0f - turnRate * 0.12f, 12.0f, 50.0f);
    previousAngle = angle;
    previousTimeUs = nowUs;
    setPivotTurn(turnRight, speed);
    delay(5);
  }

  abortMotion("Gyro turn timed out");
}

void turncompass_RR(float targetAngle)
{
  turnWithCompass(fabsf(targetAngle), targetAngle > 0);
}

void turncompass_LL(float targetAngle)
{
  turnWithCompass(fabsf(targetAngle), targetAngle < 0);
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

  if (!updateCompass()) abortMotion("Gyro read failed");
  float yawAngle1 = getCompassYaw(); // เก็บค่ามุมก่อนหมุน
  float targetAngle = turn_degree;
  const unsigned long startedAt = millis();
  const unsigned long timeout = (unsigned long)max(3000.0f, fabsf(targetAngle - BASE_ANGLE) * 100.0f);

  // ฟังก์ชันคำนวณความต่างของมุม
  auto getDeltaAngle = [&]()
  {
    if (millis() - startedAt >= timeout) abortMotion("Gyro turn timed out");
    if (!updateCompass()) abortMotion("Gyro read failed");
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

  if (!updateCompass()) abortMotion("Gyro read failed");
  float yawAngle1 = getCompassYaw(); // เก็บค่ามุมก่อนหมุน
  float targetAngle = turn_degree;
  const unsigned long startedAt = millis();
  const unsigned long timeout = (unsigned long)max(3000.0f, fabsf(targetAngle - BASE_ANGLE) * 100.0f);

  // ฟังก์ชันคำนวณความต่างของมุม
  auto getDeltaAngle = [&]()
  {
    if (millis() - startedAt >= timeout) abortMotion("Gyro turn timed out");
    if (!updateCompass()) abortMotion("Gyro read failed");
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
