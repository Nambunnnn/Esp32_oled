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
  float filteredYawRate;
};

static EncoderPIDState encoderPID{};
static HeadingPIDState headingPID = {0.0f, 0.0f};
static long encoderPIDStartDifference = 0;
static const float DRIVE_ACCELERATION = 260.0f;
static const float DRIVE_DECELERATION = 450.0f;
static const int MIN_APPROACH_SPEED = 18;

void turnGyroDegrees(float degrees, bool turnRight);

static int encoderApproachSpeed(int targetSpeed, long countsRemaining, long targetCounts)
{
  if (countsRemaining <= 0 || targetCounts <= 0 || targetSpeed == 0)
    return 0;

  const int direction = (targetSpeed < 0) ? -1 : 1;
  const int speedMagnitude = abs(constrain(targetSpeed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT));
  const int minimumSpeed = min(speedMagnitude, MIN_APPROACH_SPEED);
  const float pulsesPerSpeed = 12.0f;
  const int brakingSpeed = (int)lroundf(sqrtf(2.0f * DRIVE_DECELERATION * countsRemaining / pulsesPerSpeed));
  return direction * constrain(brakingSpeed, minimumSpeed, speedMagnitude);
}

static bool encoderDistanceReached(long countsRemaining, long targetCounts)
{
  const float speed = fabsf(encoderPID.currentBaseSpeed);
  const float stoppingCounts = encoderPID.pulseRate * (0.06f + speed / (2.0f * DRIVE_DECELERATION));
  return countsRemaining <= 0 ||
         (speed <= MIN_APPROACH_SPEED + 6 && countsRemaining <= fminf(targetCounts * 0.25f, stoppingCounts));
}

void resetEncoderPID()
{
  requireEncoders();
  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  encoderPIDStartDifference = rightCount - leftCount;
  encoderPID.integral = 0.0f;
  encoderPID.previousError = 0.0f;
  encoderPID.filteredErrorRate = 0.0f;
  encoderPID.currentBaseSpeed = 0.0f;
  encoderPID.currentCorrection = 0.0f;
  encoderPID.previousAverageCount = (leftCount + rightCount) * 0.5f;
  encoderPID.pulseRate = 0.0f;
  encoderPID.previousTimeUs = micros();

  if (!updateCompass()) abortMotion("Gyro read failed before drive");
  headingPID.targetYaw = getCompassYaw();
  headingPID.filteredYawRate = 0.0f;
}

void resetHeadingPID(float targetYaw)
{
  resetEncoderPID();
  headingPID.targetYaw = targetYaw;
}

void runEncoderPID(int baseSpeed)
{
  const float ENCODER_KP = 4.0f;
  const float ENCODER_KI = 1.0f;
  const float ENCODER_KD = 0.35f;
  const float HEADING_KP = 4.0f;
  const float HEADING_KD = 0.15f;
  const float HEADING_DEADBAND = 0.1f;
  const float MAX_ENCODER_CORRECTION = 10.0f;
  const float MAX_HEADING_CORRECTION = 18.0f;
  const float MAX_TOTAL_CORRECTION = 20.0f;
  const float CORRECTION_SPEED_RATIO = 0.30f;
  const float INTEGRAL_LIMIT = 2.0f;
  const float ERROR_DEADBAND = 1.0f;
  const float ERROR_RATE_FILTER_SECONDS = 0.05f;
  const unsigned long LOOP_US = 10000UL;

  const unsigned long nowUs = micros();
  if (nowUs - encoderPID.previousTimeUs < LOOP_US)
    return;

  const float elapsed = (nowUs - encoderPID.previousTimeUs) / 1000000.0f;
  encoderPID.previousTimeUs = nowUs;
  if (!updateCompass())
  {
    if (!compassSampleIsRecent())
      abortMotion("Gyro signal lost during drive");
    return;
  }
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
  const float averageCount = (leftCount + rightCount) * 0.5f;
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
  const float headingRate = headingPID.filteredYawRate;

  const float direction = (encoderPID.currentBaseSpeed < 0.0f) ? -1.0f : 1.0f;
  const float encoderCorrectionLimit = fminf(MAX_ENCODER_CORRECTION,
                                              fabsf(encoderPID.currentBaseSpeed) * CORRECTION_SPEED_RATIO);
  const float encoderPTerm = ENCODER_KP * error;
  const float encoderDTerm = ENCODER_KD * encoderPID.filteredErrorRate;
  const float encoderUnsaturated = encoderPTerm + encoderPID.integral + encoderDTerm;
  if (fabsf(encoderUnsaturated) < encoderCorrectionLimit || (encoderUnsaturated * error) < 0.0f)
    encoderPID.integral = constrain(encoderPID.integral + ENCODER_KI * error * dt,
                                    -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  encoderPID.currentCorrection = constrain(encoderPTerm + encoderPID.integral + encoderDTerm,
                                           -encoderCorrectionLimit, encoderCorrectionLimit);

  const float headingPTerm = HEADING_KP * headingError;
  const float headingCorrection = constrain(headingPTerm + HEADING_KD * headingRate,
                                            -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION);
  const float totalCorrectionLimit = fminf(MAX_TOTAL_CORRECTION,
                                            fabsf(encoderPID.currentBaseSpeed) * 0.45f);
  // Positive yaw is a left turn. Increase left minus right to steer back.
  float encoderCorrection = direction * encoderPID.currentCorrection;
  if (fabsf(headingError) >= HEADING_DEADBAND &&
      encoderCorrection * headingError < 0.0f)
    encoderCorrection = constrain(encoderCorrection, -fabsf(headingCorrection) * 0.25f,
                                  fabsf(headingCorrection) * 0.25f);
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
  int rightCommand = (int)lroundf(rightSpeed);
  const int trim = requestedSpeed == 0.0f ? 0 : min(2, MOTOR_SPEED_LIMIT - abs(rightCommand));
  rightCommand -= trim;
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
}

void runHeadingPID(int baseSpeed)
{
  runEncoderPID(baseSpeed);
}

static void waitForDriveToSettle()
{
  long lastLeft;
  long lastRight;
  readWheelEncoderCounts(lastLeft, lastRight);
  const unsigned long startedAt = millis();
  unsigned long stillSince = startedAt;
  while (millis() - startedAt < 220 && millis() - stillSince < 30)
  {
    delay(5);
    if (!updateCompass() && !compassSampleIsRecent())
      abortMotion("Gyro signal lost while settling");
    long left;
    long right;
    readWheelEncoderCounts(left, right);
    if (left != lastLeft || right != lastRight || fabsf(getCompassRate()) > 2.5f)
    {
      lastLeft = left;
      lastRight = right;
      stillSince = millis();
    }
  }
}

void stopEncoderDrive()
{
  const unsigned long brakingSince = millis();
  while (encoderPID.currentBaseSpeed != 0.0f && millis() - brakingSince < 300)
  {
    runEncoderPID(0);
    delay(5);
  }
  runfd(0, 0);
  encoderPID.currentBaseSpeed = 0.0f;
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
    if ((leftCount + rightCount) / 2 >= ENCODER_COUNTS_PER_WHEEL_LAP)
      break;
    runEncoderPID(encoderApproachSpeed(60, ENCODER_COUNTS_PER_WHEEL_LAP - (leftCount + rightCount) / 2,
                                       ENCODER_COUNTS_PER_WHEEL_LAP));
    delay(1);
  }

  ao();
  // runMotorSigned(1, 0); runMotorSigned(2, 0);  ao();
}

void goback_encoder(int goback) // ถอยหลังโดยใช้อนโค้อเดอร์
{
  if (goback <= 0)
  {
    ao();
    return;
  }

  ao();
  resetWheelEncoderCounts();
  resetEncoderPID();

  unsigned long lastLog = millis();
  long leftCount = 0;
  long rightCount = 0;

  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    const long averageCount = (leftCount + rightCount) / 2;
    const long countsRemaining = goback - averageCount;

    if (encoderDistanceReached(countsRemaining, goback))
    {
      stopEncoderDrive();
      break;
    }

    runEncoderPID(encoderApproachSpeed(-60, countsRemaining, goback));

    if (millis() - lastLog >= 100)
    {
      Serial.print("Reverse encoder L/R: ");
      Serial.print(leftCount);
      Serial.print(" / ");
      Serial.println(rightCount);
      lastLog = millis();
    }

    delay(1);
  }

  // runMotorSigned(1, 0); runMotorSigned(2, 0);  ao();
}

void run_encoder(int wheel_count) // wheel_count is an encoder-pulse target, not laps.
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }

  const float BASE_SPEED = 60.0f;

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
    if (averageCount >= wheel_count)
      break;
    const long countsRemaining = wheel_count - averageCount;
    runEncoderPID(encoderApproachSpeed((int)BASE_SPEED, countsRemaining, wheel_count));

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
  char result[32];
  snprintf(result, sizeof(result), "L %ld  R %ld", leftCount, rightCount);
  showScreen("Encoder distance", result);
}

// Convenient distance API: 1.0 means one wheel revolution (286 pulses).
void run_encoder_laps(float laps)
{
  if (laps <= 0.0f)
  {
    ao();
    return;
  }

  const int targetCounts = (int)(laps * ENCODER_COUNTS_PER_WHEEL_LAP + 0.5f);
  run_encoder(targetCounts);
}

//////////////////////////////////////////////////////////////////////

void run_encoder2(int wheel_count)
{
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(60, countsRemaining, wheel_count));
    delay(1);
  }

  // ao();
  runfd(0, 0); // ao();
  delay(30);
}
///////////////////////////////////////////////////////////////////////

void run_encoder3(int speed_3, int wheel_count) // สำหรับ กำหนดความเร็วและวิ่งตามระยะทางโดยencoder ถอยหลังแล้วหยุด
{
  requireFrontSensors();
  if (wheel_count <= 0 || speed_3 <= 0)
  {
    ao();
    return;
  }

  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(speed_3, countsRemaining, wheel_count));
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

  long leftCount;
  long rightCount;
  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(baseSpeed, countsRemaining, wheel_count));
    delay(1);
  }

  ao();
  delay(30);
}

//////////////////////////////////////////////////////////////////////

void run_encoder_bridge(int wheel_count) ///  สำหรับขึ้นสะพาน
{
  requireFrontSensors();
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count || !(port1 > ref1 && port2 > ref2))
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(55, countsRemaining, wheel_count));

    delay(1);
  }

  ao();
  // runMotorSigned(1, 0); runMotorSigned(2, 0);  ao();
}

/////////////////////////////////////////////////////////////////
void run_encoder_ranad(int speed_con, int wheel_count) // สำหรับ ถอยหลังข้ามทางตะเกียบ
{
  if (speed_con == 0 || wheel_count <= 0) {
    ao();
    return;
  }
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(speed_con, countsRemaining, wheel_count));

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

// Time short corrections independently of OLED refreshes. Keep integrating
// the gyro during longer pulses so their motion is included in the next check.
static void pulsePivot(bool turnRight, int power, unsigned long durationUs)
{
  setPivotTurn(turnRight, power);
  const unsigned long startUs = micros();
  unsigned long elapsedUs = 0;
  while (elapsedUs < durationUs)
  {
    const unsigned long remainingUs = durationUs - elapsedUs;
    if (remainingUs <= 2000)
    {
      delayMicroseconds(remainingUs);
      break;
    }
    delay(1);
    if (!sampleCompass())
    {
      abortMotion("Gyro signal lost during correction");
    }
    elapsedUs = micros() - startUs;
  }
  stopDrive();
}

void turnGyroDegrees(float degrees, bool turnRight)
{
  const int MAX_TURN_POWER_PERCENT = 60;
  const float TURN_TOLERANCE = 1.0f;
  const float STILL_RATE_DPS = 3.0f;
  const unsigned long SETTLE_MS = 150;
  const float BRAKE_LEAD_SECONDS = 0.10f;
  const float targetDegrees = fabsf(degrees);
  if (!isfinite(targetDegrees))
  {
    abortMotion("Invalid turn angle");
  }

  ao();
  // Re-zero yaw and refresh the gyro bias while the robot is stopped.
  calibrateYaw();
  if (!sampleCompass())
  {
    abortMotion("Gyro read failed before turn");
  }
  if (targetDegrees <= TURN_TOLERANCE)
  {
    return;
  }
  // The compass integrates yaw continuously, including across full revolutions.
  const float startYaw = getCompassYaw();
  float turnSign = 0.0f;
  float previousGyroTravel = 0.0f;
  float travelDegrees = 0.0f;

  const unsigned long turnStart = millis();
  const unsigned long timeoutMs = static_cast<unsigned long>(
      fmin(UINT32_MAX / 2U, fmax(5000.0, targetDegrees * 100.0 + 3000.0)));
  unsigned long stableSince = turnStart;
  bool correcting = false;
  bool previouslyReachedTarget = false;
  unsigned long lastPulseUs = 0;
  float yawBeforePulse = 0.0f;

  while (millis() - turnStart < timeoutMs)
  {
    if (!compassSampleIsRecent())
    {
      abortMotion("Gyro signal lost during turn");
    }
    // OLED transfers share the I2C bus and can delay yaw measurements during a fast pivot.
    if (!sampleCompass())
    {
      stopDrive();
      stableSince = millis();
      delay(2);
      continue;
    }
    const float gyroTravel = getCompassYaw() - startYaw;
    if (turnSign == 0.0f && fabsf(gyroTravel) >= TURN_TOLERANCE)
    {
      turnSign = copysignf(1.0f, gyroTravel);
    }
    if (turnSign != 0.0f)
    {
      travelDegrees += (gyroTravel - previousGyroTravel) * turnSign;
      previousGyroTravel = gyroTravel;
    }

    const float error = targetDegrees - travelDegrees;
    const float rate = getCompassRate() * turnSign;
    const bool reachedTarget = fabsf(error) <= TURN_TOLERANCE;
    if (!correcting)
    {
      // The predicted coasting distance ends the main pivot. Only a settled
      // gyro measurement can finish the turn.
      if (turnSign != 0.0f && error <= fmaxf(TURN_TOLERANCE, rate * BRAKE_LEAD_SECONDS))
      {
        stopDrive();
        correcting = true;
        stableSince = millis();
      }
      else
      {
        const float approachPower = 28.0f + 0.55f * error - 0.08f * fmaxf(rate, 0.0f);
        const int turnPower = constrain(
            static_cast<int>(lroundf(approachPower)), 32, MAX_TURN_POWER_PERCENT);
        setPivotTurn(turnRight, turnPower);
      }
    }
    else if (fabsf(rate) > STILL_RATE_DPS || reachedTarget != previouslyReachedTarget)
    {
      stableSince = millis();
    }
    else if (millis() - stableSince >= SETTLE_MS)
    {
      if (reachedTarget)
      {
        resetEncoderPID();
        Serial.printf("Turn %s: target %.2f, gyro travel %.2f, measured travel %.2f deg\n",
                      turnRight ? "right" : "left", targetDegrees, gyroTravel * turnSign, travelDegrees);
        return;
      }
      // Estimate the next pulse from the travel of the last one, including
      // coast. A pulse that barely moved the robot calls for a longer one.
      float pulseUsPerDegree = 3000.0f;
      if (lastPulseUs > 0)
      {
        const float travel = fabsf(travelDegrees - yawBeforePulse);
        pulseUsPerDegree = lastPulseUs / fmaxf(0.1f, travel);
      }
      yawBeforePulse = travelDegrees;
      const float pulseUs = 0.8f * fabsf(error) * pulseUsPerDegree;
      lastPulseUs = lroundf(constrain(pulseUs, 400.0f, 30000.0f));
      pulsePivot(error > 0.0f ? turnRight : !turnRight, 35, lastPulseUs);
      stableSince = millis();
    }
    previouslyReachedTarget = reachedTarget;
    delay(1);
  }

  stopDrive();
  Serial.printf("Gyro turn timed out at %.2f of %.2f degrees\n",
                travelDegrees, targetDegrees);
  abortMotion("Gyro turn timed out");
}

void turnEncoderDegrees(int degrees, bool turnRight)
{
  turnGyroDegrees(static_cast<float>(degrees), turnRight);
}

void turnEncoderRight(int degrees)
{
  turnEncoderDegrees(degrees, true);
}

void turnEncoderLeft(int degrees)
{
  turnEncoderDegrees(degrees, false);
}

// Keep the old function names working with the encoder-balanced pivot controller.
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
  do {
    if (millis() - startedAt >= 10000) abortMotion("Gyro turn timed out");
    if (!updateCompass()) abortMotion("Gyro read failed");
    yawAngle2 = getCompassYaw();
    direct_degree = 1000 - yawAngle2;
    runfd(50, -51);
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
  requireEncoders();
  resetWheelEncoderCounts();
  long left = 0, right = 0;
  while (speed && (left + right) / 2 < wheel_count) {
    runfd(speed, speed);
    holdDriveFor(1);
    readWheelEncoderCounts(left, right);
  }
  ao();
}

static void showWheelCount(bool showLeft)
{
  ao();
  requireEncoders();
  resetWheelEncoderCounts();
  while (sw1() == HIGH) {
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
