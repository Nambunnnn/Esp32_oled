struct EncoderPIDState
{
  float integral;
  float previousError;
  float filteredErrorRate;
  float currentBaseSpeed;
  float currentCorrection;
  unsigned long previousTimeUs;
  float previousAverageCount;
  float pulseRate;
};

struct HeadingPIDState
{
  float targetYaw;
  float integral;
  float filteredYawRate;
};

static EncoderPIDState encoderPID{};
static HeadingPIDState headingPID = {0.0f, 0.0f, 0.0f};
static long encoderPIDStartDifference = 0;
static long encoderPIDStartLeftCount = 0;
static long encoderPIDStartRightCount = 0;
static const float DRIVE_ACCELERATION = 95.0f;
static const float DRIVE_DECELERATION = 180.0f;
static const int MIN_APPROACH_SPEED = 22;

<<<<<<< HEAD
=======
bool encoderLapLimitReached()
{
  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  return leftCount - encoderPIDStartLeftCount >= ENCODER_COUNTS_PER_WHEEL_LAP &&
         rightCount - encoderPIDStartRightCount >= ENCODER_COUNTS_PER_WHEEL_LAP;
}

static bool encoderCountsReached(long leftCount, long rightCount, long targetCount)
{
  return leftCount >= targetCount && rightCount >= targetCount;
}

static long averageWheelEncoderCounts(long m2Count, long m4Count)
{
  // Pulse counters are nonnegative. Their sum can exceed a signed AVR long.
  const unsigned long total = static_cast<unsigned long>(m2Count) + m4Count;
  return total / 2;
}

static float wrapAngle180(float angle)
{
  while (angle > 180.0f)
    angle -= 360.0f;
  while (angle < -180.0f)
    angle += 360.0f;
  return angle;
}



static int speedForStoppingDistance(int speedLimit, int minimumSpeed, int32_t remaining, float deceleration)
{
  const float pulsesPerSpeed = 12.0f;
  const float brakingSpeed = sqrtf(2.0f * deceleration * remaining / pulsesPerSpeed);
  return (int)lroundf(constrain(brakingSpeed, min(minimumSpeed, speedLimit), speedLimit));
}

>>>>>>> transfer
static int encoderApproachSpeed(int targetSpeed, long countsRemaining, long targetCounts)
{
  if (countsRemaining <= 0 || targetCounts <= 0 || targetSpeed == 0)
    return 0;

  const int direction = (targetSpeed < 0) ? -1 : 1;
  const int speedMagnitude = abs(constrain(targetSpeed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT));
  return direction * speedForStoppingDistance(speedMagnitude, MIN_APPROACH_SPEED, countsRemaining, DRIVE_DECELERATION);
}

void resetEncoderPID()
{
  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  encoderPIDStartDifference = rightCount - leftCount;
  encoderPIDStartLeftCount = leftCount;
  encoderPIDStartRightCount = rightCount;
  encoderPID.integral = 0.0f;
  encoderPID.previousError = 0.0f;
  encoderPID.filteredErrorRate = 0.0f;
  encoderPID.currentBaseSpeed = 0.0f;
  encoderPID.currentCorrection = 0.0f;
  encoderPID.previousAverageCount = (static_cast<float>(leftCount) + rightCount) * 0.5f;
  encoderPID.pulseRate = 0.0f;
  encoderPID.previousTimeUs = micros();

<<<<<<< HEAD
  if (!updateCompass())
    abortMotion("Gyro read failed before drive");
  headingPID.targetYaw = isfinite(routeTargetYaw) ? routeTargetYaw : getCompassYaw();
  headingPID.filteredYawRate = 0.0f;
}

void runEncoderPID(int baseSpeed)
{
  const float ENCODER_KP = 4.0f;
  const float ENCODER_KI = 0.5f;
  const float ENCODER_KD = 0.05f;

  const float HEADING_KP = 15.0f;
  const float HEADING_KD = 1.0f;
  const float HEADING_DEADBAND = 0.05f;

  const float MAX_ENCODER_CORRECTION = 8.0f;
  const float MAX_HEADING_CORRECTION = 22.0f;
  const float MAX_TOTAL_CORRECTION = 25.0f;

  const float CORRECTION_SPEED_RATIO = 0.40f;
  const float INTEGRAL_LIMIT = 4.0f;
  const float ERROR_DEADBAND = 0.5f;
=======
  if (gyroReady && !sampleCompass()) abortMotion("Gyro read failed before drive");
  headingPID.targetYaw = getCompassYaw();
  headingPID.integral = 0.0f;
  headingPID.filteredYawRate = 0.0f;
}

void resetHeadingPID(float targetYaw)
{
  resetEncoderPID();
  headingPID.targetYaw = targetYaw;
}

static bool updateEncoderSpeeds(int baseSpeed, int &leftCommand, int &rightCommand)
{
  const float GYRO_HEADING_KP = 3.8f;
  const float GYRO_HEADING_KI = 1.2f;
  const float GYRO_HEADING_KD = 0.22f;
  const float GYRO_INTEGRAL_LIMIT = 12.0f;
  const float HEADING_DEADBAND = 0.10f;
  const float MAX_HEADING_CORRECTION = 30.0f;

  // Use the gyro/compass as primary heading control when available so wheel
  // slip or speed mismatch (e.g. M3) cannot pull the robot off course.
  // M2 (left) and M4 (right) encoders provide secondary sync (or primary if no gyro).
  const float ENCODER_KP = gyroReady ? 1.2f : 2.5f;
  const float ENCODER_KI = gyroReady ? 0.15f : 0.5f;
  const float ENCODER_KD = gyroReady ? 0.12f : 0.25f;
  const float MAX_ENCODER_CORRECTION = gyroReady ? 10.0f : 22.0f;
  const float MAX_TOTAL_CORRECTION = 32.0f;
  const float CORRECTION_SPEED_RATIO = gyroReady ? 0.50f : 0.45f;
  const float ENCODER_INTEGRAL_LIMIT = gyroReady ? 4.0f : 6.0f;
  const float ERROR_DEADBAND = 1.0f;
>>>>>>> transfer
  const float ERROR_RATE_FILTER_SECONDS = 0.05f;

  const unsigned long LOOP_US = 10000UL;

  // Keep gyro yaw integration accurate without OLED I2C stalls during driving.
  if (gyroReady && !sampleCompass() && !compassSampleIsRecent())
    abortMotion("Gyro signal lost during drive");

  const unsigned long nowUs = micros();
  if (nowUs - encoderPID.previousTimeUs < LOOP_US)
    return false;

  const float elapsed = (nowUs - encoderPID.previousTimeUs) / 1000000.0f;
  encoderPID.previousTimeUs = nowUs;
  const float dt = constrain(elapsed, 0.005f, 0.05f);

  const float requestedSpeed = constrain(baseSpeed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  const bool accelerating = requestedSpeed * encoderPID.currentBaseSpeed >= 0.0f &&
                            fabsf(requestedSpeed) > fabsf(encoderPID.currentBaseSpeed);
  const float rampRate = accelerating ? DRIVE_ACCELERATION : DRIVE_DECELERATION;
  const float maxSpeedChange = rampRate * dt;
  encoderPID.currentBaseSpeed += constrain(requestedSpeed - encoderPID.currentBaseSpeed, -maxSpeedChange, maxSpeedChange);

  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  const float averageCount = (static_cast<float>(leftCount) + rightCount) * 0.5f;
  const float pulseRate = (averageCount - encoderPID.previousAverageCount) / elapsed;
  encoderPID.previousAverageCount = averageCount;
  encoderPID.pulseRate += dt / (0.05f + dt) * (pulseRate - encoderPID.pulseRate);
  float error = (float)(rightCount - leftCount - encoderPIDStartDifference);
  if (fabsf(error) <= ERROR_DEADBAND)
    error = 0.0f;

  const float errorRate = (error - encoderPID.previousError) / dt;
  const float filterAlpha = dt / (ERROR_RATE_FILTER_SECONDS + dt);
  encoderPID.filteredErrorRate += filterAlpha * (errorRate - encoderPID.filteredErrorRate);
  encoderPID.previousError = error;

<<<<<<< HEAD
  float headingError = getCompassYaw() - headingPID.targetYaw;
  while (headingError > 180.0f)
    headingError -= 360.0f;
  while (headingError < -180.0f)
    headingError += 360.0f;
  if (fabsf(headingError) < HEADING_DEADBAND)
    headingError = 0.0f;
  const float headingRateAlpha = dt / (0.05f + dt);
  headingPID.filteredYawRate += headingRateAlpha *
                                (getCompassRate() - headingPID.filteredYawRate);
  // The first deliberate pivot establishes the mounted gyro's polarity.
  const float leftSign = leftTurnYawSign == 0.0f ? 1.0f : leftTurnYawSign;
  headingError *= leftSign;
  const float headingRate = headingPID.filteredYawRate * leftSign;

=======
  const bool integrating = fabsf(encoderPID.currentBaseSpeed) >= 5.0f && requestedSpeed != 0.0f;
  if (requestedSpeed == 0.0f)
  {
    encoderPID.integral = 0.0f;
    headingPID.integral = 0.0f;
  }
>>>>>>> transfer
  const float direction = (encoderPID.currentBaseSpeed < 0.0f) ? -1.0f : 1.0f;
  const float encoderCorrectionLimit = fminf(MAX_ENCODER_CORRECTION,
                                             fabsf(encoderPID.currentBaseSpeed) * CORRECTION_SPEED_RATIO);
  const float encoderPTerm = ENCODER_KP * error;
  const float encoderDTerm = ENCODER_KD * encoderPID.filteredErrorRate;
  const float encoderUnsaturated = encoderPTerm + encoderPID.integral + encoderDTerm;
  if (integrating && (fabsf(encoderUnsaturated) < encoderCorrectionLimit || (encoderUnsaturated * error) < 0.0f))
    encoderPID.integral = constrain(encoderPID.integral + ENCODER_KI * error * dt,
                                    -ENCODER_INTEGRAL_LIMIT, ENCODER_INTEGRAL_LIMIT);
  encoderPID.currentCorrection = constrain(encoderPTerm + encoderPID.integral + encoderDTerm,
                                           -encoderCorrectionLimit, encoderCorrectionLimit);

  float headingError = 0.0f;
  float headingCorrection = 0.0f;
  if (gyroReady)
  {
    headingError = wrapAngle180(getCompassYaw() - headingPID.targetYaw);
    if (fabsf(headingError) < HEADING_DEADBAND)
      headingError = 0.0f;
    const float headingRateAlpha = dt / (0.04f + dt);
    headingPID.filteredYawRate += headingRateAlpha *
                                  (getCompassRate() - headingPID.filteredYawRate);
    const float headingPTerm = GYRO_HEADING_KP * headingError;
    const float headingDTerm = GYRO_HEADING_KD * headingPID.filteredYawRate;
    const float headingUnsaturated = headingPTerm + headingPID.integral + headingDTerm;
    if (integrating && (fabsf(headingUnsaturated) < MAX_HEADING_CORRECTION || (headingUnsaturated * headingError) < 0.0f))
      headingPID.integral = constrain(headingPID.integral + GYRO_HEADING_KI * headingError * dt,
                                      -GYRO_INTEGRAL_LIMIT, GYRO_INTEGRAL_LIMIT);
    headingCorrection = constrain(headingPTerm + headingPID.integral + headingDTerm,
                                  -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION);
  }

  const float totalCorrectionLimit = fminf(MAX_TOTAL_CORRECTION,
<<<<<<< HEAD
                                           fabsf(encoderPID.currentBaseSpeed) * 0.45f);
=======
                                            fabsf(encoderPID.currentBaseSpeed) * 0.50f);
>>>>>>> transfer
  // Positive yaw is a left turn. Increase left minus right to steer back.
  float encoderCorrection = direction * encoderPID.currentCorrection;
  if (gyroReady && fabsf(headingError) >= 0.5f && encoderCorrection * headingError < 0.0f)
    encoderCorrection = 0.0f;
  const float signedCorrection = constrain(encoderCorrection + headingCorrection,
                                           -totalCorrectionLimit, totalCorrectionLimit);
  float rightSpeed = encoderPID.currentBaseSpeed - signedCorrection;
  float leftSpeed = encoderPID.currentBaseSpeed + signedCorrection;
  const float peakSpeed = fmaxf(fabsf(rightSpeed), fabsf(leftSpeed));
  if (peakSpeed > MOTOR_SPEED_LIMIT)
  {
    const float scale = MOTOR_SPEED_LIMIT / peakSpeed;
    rightSpeed *= scale;
    leftSpeed *= scale;
  }
<<<<<<< HEAD
  int rightCommand = (int)lroundf(rightSpeed);
  int leftCommand = (int)lroundf(leftSpeed);
  if (requestedSpeed != 0.0f && encoderPID.currentBaseSpeed != 0.0f)
  {
    const int direction = encoderPID.currentBaseSpeed < 0.0f ? -1 : 1;
    const int minimumCommand = min(MOTOR_START_KICK_PERCENT, MOTOR_SPEED_LIMIT);
    const int minimumWheelCommand = min(abs(leftCommand), abs(rightCommand));
    const int commonBoost = max(0, minimumCommand - minimumWheelCommand);
    leftCommand += direction * commonBoost;
    rightCommand += direction * commonBoost;
  }
  runfd(leftCommand, rightCommand);
=======
  leftCommand = (int)lroundf(leftSpeed);
  rightCommand = (int)lroundf(rightSpeed);
  return true;
}

void runEncoderPID(int baseSpeed)
{
  int leftCommand, rightCommand;
  if (updateEncoderSpeeds(baseSpeed, leftCommand, rightCommand))
    runfd(leftCommand, rightCommand);
>>>>>>> transfer
}

void runHeadingPID(int baseSpeed)
{
  runEncoderPID(baseSpeed);
}

<<<<<<< HEAD
static void waitForDriveToSettle()
{
  long lastLeft;
  long lastRight;
  readWheelEncoderCounts(lastLeft, lastRight);
  const unsigned long startedAt = millis();
  unsigned long stillSince = startedAt;
  const char *unsettledReason = "Wheels did not settle";
  while (millis() - stillSince < 40)
  {
    delay(5);
    if (!sampleCompass())
      abortMotion("Gyro signal lost while settling");
    long left;
    long right;
    readWheelEncoderCounts(left, right);
    if (left != lastLeft || right != lastRight)
    {
      unsettledReason = "Wheels did not settle";
      lastLeft = left;
      lastRight = right;
      stillSince = millis();
    }
    if (fabsf(getCompassRate()) > 2.5f)
    {
      unsettledReason = "Gyro did not settle";
      stillSince = millis();
    }
    if (millis() - startedAt >= 700)
      abortMotion(unsettledReason);
  }
}

=======
>>>>>>> transfer
void stopEncoderDrive()
{
  encoderPID.integral = 0.0f;
  encoderPID.currentBaseSpeed = 0.0f;
  encoderPID.currentCorrection = 0.0f;
  headingPID.integral = 0.0f;
  stopDrive();
}

void runblock_encoder()
{
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    if (encoderCountsReached(leftCount, rightCount, ENCODER_COUNTS_PER_WHEEL_LAP))
      break;
    const long countsRemaining = ENCODER_COUNTS_PER_WHEEL_LAP - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed(60, countsRemaining,
                                       ENCODER_COUNTS_PER_WHEEL_LAP));
    delay(1);
  }

  ao();
  // runMotorSigned(1, 0); runMotorSigned(2, 0);  ao();
}

// The old route offsets were measured with 423 counts per block on the ESP32.
static long routeOffsetCounts(int esp32Counts)
{
  return (ENCODER_COUNTS_PER_WHEEL_LAP * esp32Counts + 211L) / 423L;
}

static void driveStraightDistance(int speed, long target)
{
  stopEncoderDrive();
  if (target <= 0 || speed == 0) return;
  resetWheelEncoderCounts();
  resetEncoderPID();
  const int limit = abs(constrain(speed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT));
  const int crawl = min(MIN_APPROACH_SPEED, limit);
  long left, right;
  while (true) {
    readWheelEncoderCounts(left, right);
    const long remaining = target - averageWheelEncoderCounts(left, right);
    // Cut power just before the center. Limit the predicted coast to 1 cm.
    const float coast = fminf(encoderPID.pulseRate * 0.040f, ENCODER_COUNTS_PER_WHEEL_LAP / 30.0f);
    if (remaining <= coast) break;

    // Estimate braking distance from actual speed in counts/s, so a change
    // of encoder or wheel diameter does not change the deceleration profile.
    const float base = fabsf(encoderPID.currentBaseSpeed);
    const float countsPerSpeed = encoderPID.pulseRate / fmaxf(1.0f, base);
    const float brakingSpeed = sqrtf(2.0f * DRIVE_DECELERATION * (remaining - coast) /
                                     fmaxf(0.01f, countsPerSpeed));
    const int approach = (int)lroundf(constrain(brakingSpeed, crawl, limit));
    runEncoderPID(speed > 0 ? approach : -approach);
    delay(1);
  }
  stopEncoderDrive();
  // Keep coast pulses in this segment instead of charging them to the next one.
  unsigned long stoppedAt = millis(), lastPulseAt = stoppedAt;
  while (millis() - lastPulseAt < 60 && millis() - stoppedAt < 300) {
    delay(5);
    const long previousLeft = left, previousRight = right;
    readWheelEncoderCounts(left, right);
    if (left != previousLeft || right != previousRight) lastPulseAt = millis();
  }
  Serial.print(F("Target / M2 / M4: "));
  Serial.print(target);
  Serial.print('/');
  Serial.print(left);
  Serial.print('/');
  Serial.println(right);
}

void goback_encoder(long counts)
{
  driveStraightDistance(-60, counts);
}

void run_encoder(int wheel_count) // wheel_count is an encoder-pulse target, not laps.
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }

  const float BASE_SPEED = 60.0f;
  const long targetCount = wheel_count;

  ao();
  resetWheelEncoderCounts();
  resetEncoderPID();

  unsigned long lastDisplayTime = millis();
  long leftCount = 0;
  long rightCount = 0;

  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);

    const long averageCount = (leftCount + rightCount) / 2;
    if (encoderCountsReached(leftCount, rightCount, targetCount))
      break;
    const long countsRemaining = targetCount - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed((int)BASE_SPEED, countsRemaining, targetCount));

    delay(1);
    const unsigned long now = millis();
    if (now - lastDisplayTime >= 100)
    {
      Serial.print("Encoder L/R/avg: ");
      Serial.print(leftCount);
      Serial.print(" / ");
      Serial.print(rightCount);
      Serial.print(" / ");
      Serial.println(averageCount);

      lastDisplayTime = now;
    }
  }

  ao();
  readWheelEncoderCounts(leftCount, rightCount);
  char result[32];
  snprintf(result, sizeof(result), "L %ld  R %ld", leftCount, rightCount);
  showScreen("Encoder distance", result);
}

// Convenient distance API: 1.0 means one calibrated 30x30 block.
void run_encoder_laps(float laps)
{
  if (laps <= 0.0f)
  {
    ao();
    return;
  }

  runForwardPIDForEncoderCounts(60, lroundf(laps * ENCODER_COUNTS_PER_WHEEL_LAP));
}

//////////////////////////////////////////////////////////////////////

void run_encoder2(int wheel_count)
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }
  const long targetCount = wheel_count;
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if (encoderCountsReached(leftCount, rightCount, targetCount))
      break;
    const long countsRemaining = targetCount - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed(60, countsRemaining, targetCount));
    delay(1);
  }

  // ao();
  runfd(0, 0); // ao();
  delay(30);
}
///////////////////////////////////////////////////////////////////////

void run_encoder3(int speed_3, int wheel_count) // สำหรับ กำหนดความเร็วและวิ่งตามระยะทางโดยencoder ถอยหลังแล้วหยุด
{
  if (wheel_count <= 0 || speed_3 <= 0)
  {
    ao();
    return;
  }

  resetWheelEncoderCounts();
  resetEncoderPID();
  const long targetCount = wheel_count;

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if (encoderCountsReached(leftCount, rightCount, targetCount))
      break;
    const long countsRemaining = targetCount - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed(speed_3, countsRemaining, targetCount));
    delay(1);
  }

  // ao();
  runfd(0, 0); // ao();
  delay(30);
  linestop();
  ao();
  ////////----------------------------------------------------------------------------------------------

  //============== เจอเส้นดำ หลังถอยหลังแล้วตั้งลำ ==========================================

  ao();
}

////////////////////// PID //////////////////////////////////////

void run_encoder_headingPID(int baseSpeed, int wheel_count)
{
  if (wheel_count <= 0 || baseSpeed == 0)
  {
    ao();
    return;
  }

  resetWheelEncoderCounts();
  resetEncoderPID();
  const long targetCount = wheel_count;

  long leftCount;
  long rightCount;
  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    if (encoderCountsReached(leftCount, rightCount, targetCount))
      break;
    const long countsRemaining = targetCount - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed(baseSpeed, countsRemaining, targetCount));
    delay(1);
  }

  ao();
  delay(30);
}

//////////////////////////////////////////////////////////////////////

void run_encoder_bridge(int wheel_count) ///  สำหรับขึ้นสะพาน
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }
  const long targetCount = wheel_count;
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if (encoderCountsReached(leftCount, rightCount, targetCount) || !(port1 > ref1 && port2 > ref2))
      break;
    const long countsRemaining = targetCount - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed(55, countsRemaining, targetCount));

    delay(1);
  }

  ao();
  // runMotorSigned(1, 0); runMotorSigned(2, 0);  ao();
}

/////////////////////////////////////////////////////////////////
void run_encoder_ranad(int speed_con, int wheel_count) // สำหรับ ถอยหลังข้ามทางตะเกียบ
{
  if (speed_con == 0 || wheel_count <= 0)
  {
    ao();
    return;
  }
  resetWheelEncoderCounts();
  resetEncoderPID();
  const long targetCount = wheel_count;

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if (encoderCountsReached(leftCount, rightCount, targetCount))
      break;
    const long countsRemaining = targetCount - min(leftCount, rightCount);
    runEncoderPID(encoderApproachSpeed(speed_con, countsRemaining, targetCount));

    delay(1);
  }

  // ao();
  runfd(0, 0); // ao();
  delay(30);
}
////////////////////////////////////////////////////////////////////

static void setPivotTurn(bool turnRight, int speed)
{
  if (speed <= 0)
  {
    runfd(0, 0);
    return;
  }

  if (turnRight)
  {
    runfd(speed, -speed);
  }
  else
  {
    runfd(-speed, speed);
  }
}

static void turnEncoderPivot(int degrees, bool turnRight)
{
  ao();
  const long target = (labs((long)degrees) * TURN_COUNTS_PER_90 + 45) / 90;
  if (target <= 0)
    return;
  const int MIN_PIVOT_SPEED = 32;
  const int MAX_PIVOT_SPEED = 55;
  resetWheelEncoderCounts();
  const unsigned long started = millis();
  const unsigned long timeout = 3000UL + 30UL * target;
  bool leftDone = false;
  bool rightDone = false;
  while (!leftDone || !rightDone) {
    long leftCount = 0;
    long rightCount = 0;
    readWheelEncoderCounts(leftCount, rightCount); // M2 (left), M4 (right)

    const long leftRem = target - leftCount;
    const long rightRem = target - rightCount;
    leftDone = leftRem <= 0;
    rightDone = rightRem <= 0;

    int leftSpeed = 0;
    int rightSpeed = 0;
    if (!leftDone) {
      const int mag = max(MIN_PIVOT_SPEED, abs(encoderApproachSpeed(MAX_PIVOT_SPEED, leftRem, target)));
      leftSpeed = turnRight ? mag : -mag;
    }
    if (!rightDone) {
      const int mag = max(MIN_PIVOT_SPEED, abs(encoderApproachSpeed(MAX_PIVOT_SPEED, rightRem, target)));
      rightSpeed = turnRight ? -mag : mag;
    }
    runfd(leftSpeed, rightSpeed);

    if (millis() - started >= timeout)
      abortMotion("Encoder turn timeout");
    delay(1);
  }
  ao();
}

void turnGyroDegrees(float degrees, bool turnRight)
{
<<<<<<< HEAD
  const int TURN_POWER_PERCENT = (turnRight) ? 75 : 100;
  constexpr int APPROACH_POWER_PERCENT = 100;
  constexpr float TURN_TOLERANCE = 0.4f;
  const float magnitude = fabsf(degrees);
  if (!isfinite(magnitude))
    abortMotion("Invalid turn angle");

  stopDrive();
  waitForDriveToSettle();
  if (magnitude <= TURN_TOLERANCE)
    return;

  if (!sampleCompass())
    abortMotion("Gyro read failed before turn");

  const float startYaw = getCompassYaw();
  // Relative calls can follow a deliberate realignment. Carry only the last turn's residual.
  const float referenceYaw = isfinite(routeTargetYaw) ? routeTargetYaw : startYaw + lastTurnErrorYaw;
  const float signedDegrees = turnRight ? -magnitude : magnitude;
  const unsigned long startedAt = millis();
  const unsigned long timeoutMs = static_cast<unsigned long>(
      fmin(UINT32_MAX / 2U, fmax(5000.0, magnitude * 100.0 + 3000.0)));
  float coastSeconds = 0.003f;
  bool driving = false;
  bool drivingRight = turnRight;
  unsigned long driveStartedAt = startedAt;

  while (millis() - startedAt < timeoutMs)
  {
    const unsigned long previousSample = lastCompassSample;
    if (!sampleCompass() || lastCompassSample - previousSample > COMPASS_SAMPLE_LIMIT_US)
      abortMotion("Gyro signal lost during turn");

    const float yaw = getCompassYaw();
    if (leftTurnYawSign == 0.0f)
    {
      // Learn only after a commanded move from rest, then reuse for both directions.
      const float travel = yaw - startYaw;
      if (driving && fabsf(travel) >= 0.8f)
        leftTurnYawSign = copysignf(1.0f, travel) * (turnRight ? -1.0f : 1.0f);
      else
      {
        const float power = APPROACH_POWER_PERCENT + 2.5f * magnitude + 0.12f * (millis() - startedAt);
        setPivotTurn(turnRight, lroundf(fminf(power, TURN_POWER_PERCENT)));
        driving = true;
        delay(2);
        continue;
      }
    }

    // Use unwrapped yaw so commands larger than a half turn keep their direction.
    const float targetYaw = referenceYaw + signedDegrees * leftTurnYawSign;
    const float error = (targetYaw - yaw) * leftTurnYawSign;
    const float remaining = fabsf(error);
    const bool needRight = error < 0.0f;
    const float rate = getCompassRate();
    const float closingRate = rate * leftTurnYawSign * (needRight ? -1.0f : 1.0f);
    const float coastDegrees = fmaxf(0.0f, closingRate * coastSeconds);

    if (remaining <= TURN_TOLERANCE ||
        (driving && (drivingRight != needRight || remaining <= coastDegrees)))
    {
      stopDrive();
      waitForDriveToSettle();
      const float settledYaw = getCompassYaw();
      const float finalError = (targetYaw - settledYaw) * leftTurnYawSign;
      if (fabsf(finalError) <= TURN_TOLERANCE)
      {
        lastTurnErrorYaw = targetYaw - settledYaw;
        if (isfinite(routeTargetYaw))
          routeTargetYaw = targetYaw;
        showAngleDebug(settledYaw);
        Serial.printf("Turn %s %.1f deg, target yaw %.2f, settled yaw %.2f, error %.2f, %lu ms\n",
                      turnRight ? "right" : "left", magnitude, targetYaw, settledYaw,
                      finalError, millis() - startedAt);
        return;
      }

      if (fabsf(rate) > 25.0f)
        coastSeconds = constrain((settledYaw - yaw) / rate, 0.005f, 0.18f);
      driving = false;
    }
    else
    {
      if (!driving)
        driveStartedAt = millis();
      driving = true;
      drivingRight = needRight;
      // Taper near the predicted stopping point. Allow extra torque if static friction holds the wheels.
      float power = APPROACH_POWER_PERCENT + 2.5f * (remaining - coastDegrees);
      if (fabsf(rate) < 3.0f)
        power += (millis() - driveStartedAt) * 0.12f;
      setPivotTurn(needRight, lroundf(constrain(power, (float)APPROACH_POWER_PERCENT, (float)TURN_POWER_PERCENT)));
    }
    delay(2);
  }

=======
  const int MAX_TURN_SPEED = 65;
  const int MIN_TURN_SPEED = 32;
  const float TURN_KP = 1.8f;
  const float TURN_KD = 0.06f;
  const float TURN_TOLERANCE = 1.2f;
  const float STILL_RATE_DPS = 3.0f;
  const unsigned long SETTLE_MS = 60;

  const float targetDegrees = fabsf(degrees);
  if (!isfinite(targetDegrees))
    abortMotion("Invalid turn angle");

  ao();
  calibrateYaw();
  if (!sampleCompass())
    abortMotion("Gyro read failed before turn");
  if (targetDegrees <= TURN_TOLERANCE)
    return;

  const float startYaw = getCompassYaw();
  float turnSign = (targetDegrees < 3.0f) ? (turnRight ? -1.0f : 1.0f) : 0.0f;
  float travelDegrees = 0.0f;

  const unsigned long turnStart = millis();
  const unsigned long timeoutMs = (unsigned long)fmax(4000.0, targetDegrees * 90.0 + 2500.0);
  unsigned long stableSince = turnStart;
  uint8_t consecutiveReadFailures = 0;
  enum class Phase { Turning, Settling };
  Phase phase = Phase::Turning;

  while (millis() - turnStart < timeoutMs)
  {
    if (!compassSampleIsRecent())
      abortMotion("Gyro signal lost during turn");

    // Read gyro directly without triggering OLED I2C transfers mid-turn.
    if (!sampleCompass())
    {
      if (++consecutiveReadFailures >= 5)
        abortMotion("Gyro signal lost during turn");
      stopDrive();
      stableSince = millis();
      delay(2);
      continue;
    }
    consecutiveReadFailures = 0;

    const float gyroTravel = getCompassYaw() - startYaw;
    if (turnSign == 0.0f && fabsf(gyroTravel) >= 1.5f)
    {
      turnSign = (gyroTravel >= 0.0f) ? 1.0f : -1.0f;
      if ((turnRight && turnSign > 0.0f) || (!turnRight && turnSign < 0.0f))
        Serial.println("Note: Gyro Z sign is inverted");
    }
    if (turnSign != 0.0f)
      travelDegrees = gyroTravel * turnSign;

    const unsigned long now = millis();
    const float error = targetDegrees - travelDegrees;
    const float rate = getCompassRate() * turnSign;
    const bool reachedTarget = fabsf(error) <= TURN_TOLERANCE;

    if (phase == Phase::Turning)
    {
      if (turnSign != 0.0f && fabsf(error) <= TURN_TOLERANCE)
      {
        stopDrive();
        stableSince = now;
        phase = Phase::Settling;
      }
      else
      {
        const float errorDirection = error >= 0.0f ? 1.0f : -1.0f;
        const float rateTowardTarget = rate * errorDirection;
        const float pdSpeed = TURN_KP * fabsf(error) - TURN_KD * rateTowardTarget;
        const int speed = (int)constrain(lroundf(pdSpeed), MIN_TURN_SPEED, MAX_TURN_SPEED);
        const bool direction = error >= 0.0f ? turnRight : !turnRight;
        setPivotTurn(direction, speed);
      }
    }
    else
    {
      if (fabsf(rate) > STILL_RATE_DPS)
      {
        stableSince = now;
      }
      else if (now - stableSince >= SETTLE_MS)
      {
        if (reachedTarget)
        {
          stopDrive();
          resetEncoderPID();
          Serial.print(turnRight ? "Turn R target=" : "Turn L target=");
          Serial.print(targetDegrees, 1);
          Serial.print(" measured=");
          Serial.print(travelDegrees, 1);
          Serial.print(" ms=");
          Serial.println(now - turnStart);
          return;
        }
        phase = Phase::Turning;
      }
    }

    delay(2);
  }

  stopDrive();
  Serial.print("Gyro turn timeout at ");
  Serial.print(travelDegrees, 1);
  Serial.print(" / ");
  Serial.println(targetDegrees, 1);
>>>>>>> transfer
  abortMotion("Gyro turn timed out");
}

void turnDegrees(float degrees, bool turnRight)
{
  if (gyroReady)
    turnGyroDegrees(degrees, turnRight);
  else
    turnEncoderPivot(lroundf(fabsf(degrees)), turnRight);
}

void turnEncoderDegrees(int degrees, bool turnRight)
{
  turnDegrees(static_cast<float>(degrees), turnRight);
}

void turnEncoderRight(int degrees)
{
  turnDegrees(static_cast<float>(degrees), true);
}

void turnEncoderLeft(int degrees)
{
  turnDegrees(static_cast<float>(degrees), false);
}

// Keep the old function names working with the gyro/encoder pivot controller.
void RR_encoder()
{
  turnEncoderRight(90);
}

void LL_encoder()
{
  turnEncoderLeft(90);
}

void RR2_encoder()
{
  ao();
  resetWheelEncoderCounts();
  const unsigned long startedAt = millis();
<<<<<<< HEAD
  do
  {
    if (millis() - startedAt >= 10000)
      abortMotion("Gyro turn timed out");
    if (!updateCompass())
      abortMotion("Gyro read failed");
=======
  do {
    if (millis() - startedAt >= 10000) abortMotion("Gyro turn timed out");
    if (!sampleCompass()) abortMotion("Gyro read failed");
>>>>>>> transfer
    yawAngle2 = getCompassYaw();
    direct_degree = 1000 - yawAngle2;
    runfd(50, -50);
    holdDriveFor(1);
  } while (direct_degree < 1070);
  ao();
  ao();
}

void menu_encoder()
{
  long leftCount, rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  currentnumber = rightCount;
  if (currentnumber - lastnumber >= 30)
  {
    lastnumber = currentnumber;
    // if (currentnumber > lastnumber)
    Serial.print("shownumber : ");
    menunumber++;
    Serial.println(menunumber);
  }
  if (menunumber > 10)
  {
    menunumber = 0;
  }

} // end menu_encoder()
//////////////////////////////////////////////////////////
/////// For test //////////////
void testStraightNoPID(int speed, int wheel_count)
{
  resetWheelEncoderCounts();
  long left = 0, right = 0;
  while (speed && (left + right) / 2 < wheel_count)
  {
    runfd(speed, speed);
    holdDriveFor(1);
    readWheelEncoderCounts(left, right);
  }
  ao();
}

static void showWheelCount(bool showLeft)
{
  ao();
  resetWheelEncoderCounts();
  while (sw1() == HIGH)
  {
    long left, right;
    readWheelEncoderCounts(left, right);
    char count[24];
    snprintf(count, sizeof(count), "%ld", showLeft ? left : right);
    showScreen(showLeft ? "Left encoder" : "Right encoder", count);
    Serial.println(count);
    delay(100);
  }
}

void show_left_wheel_count() { showWheelCount(true); }
void show_right_wheel_count() { showWheelCount(false); }
