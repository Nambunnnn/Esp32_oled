#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <driver/ledc.h>
#include <esp32-hal-matrix.h>

namespace Board
{
  constexpr uint8_t unassigned = 0;
  constexpr uint8_t leftForward = 27, leftReverse = 26;
  constexpr uint8_t rightForward = 16, rightReverse = 17;
  // GPIO15 is sampled at reset. Check the left encoder output during power-up.
  constexpr uint8_t encoderLeft = 14, encoderRight = 12;
  // GPIO36 needs the board/external pull-up. Zero means unwired, never GPIO0.
  constexpr uint8_t sw1 = 36;
  constexpr uint8_t knob = 34;
  // P2 is plugged into IO6 (GPIO5), which cannot sample its analog signal.
  constexpr uint8_t p1 = 35, p2 = 5, p3 = 25, p4 = 13;
  // Servo header GPIO33; Arduino ESP32 also names this pin A5.
  constexpr uint8_t cubeServo = 33;
  constexpr uint8_t sda = 21, scl = 22;
  constexpr uint8_t mpuAddress = 0x68;
  constexpr uint8_t oledAddresses[] = {0x3C, 0x3D};

  constexpr bool outputPin(uint8_t pin)
  {
    // Exclude module flash, USB serial and unbonded pins on ESP32-WROOM.
    return pin == 2 || pin == 4 || pin == 5 || (pin >= 12 && pin <= 19) ||
           (pin >= 21 && pin <= 23) || (pin >= 25 && pin <= 27) || pin == 32 || pin == 33;
  }
  constexpr bool inputPin(uint8_t pin)
  {
    return outputPin(pin) || pin == 34 || pin == 35 || pin == 36 || pin == 39;
  }
  constexpr bool adcPin(uint8_t pin)
  {
    return pin == 2 || pin == 4 || (pin >= 12 && pin <= 15) ||
           (pin >= 25 && pin <= 27) || (pin >= 32 && inputPin(pin));
  }
  constexpr uint8_t assignedPins[] = {leftForward, leftReverse, rightForward, rightReverse,
                                      encoderLeft, encoderRight, sw1, knob,
                                      p1, p2, p3, p4, cubeServo, sda, scl};
  constexpr bool uniquePins(unsigned i, unsigned j)
  {
    return i == sizeof(assignedPins) ? true : j == i ? uniquePins(i + 1, 0)
                                                     : (assignedPins[i] == unassigned || assignedPins[i] != assignedPins[j]) && uniquePins(i, j + 1);
  }
  static_assert(uniquePins(0, 0), "Two peripherals use the same ESP32 GPIO");
  static_assert(outputPin(leftForward) && outputPin(leftReverse) && outputPin(rightForward) &&
                    outputPin(rightReverse) && outputPin(sda) && outputPin(scl) &&
                    (!cubeServo || outputPin(cubeServo)),
                "Invalid output pin");
  static_assert(inputPin(sw1) &&
                    (!encoderLeft || inputPin(encoderLeft)) && (!encoderRight || inputPin(encoderRight)),
                "Invalid input pin");
  static_assert(adcPin(knob) && (!p1 || adcPin(p1)) &&
              (!p2 || inputPin(p2)) &&
              (!p3 || adcPin(p3)) && (!p4 || adcPin(p4)),
              "Invalid sensor pin");
  static_assert((mpuAddress == 0x68 || mpuAddress == 0x69) &&
                    mpuAddress != oledAddresses[0] && mpuAddress != oledAddresses[1],
                "Invalid I2C addresses");
}

const char *menuName(int item);
void turnGyroDegrees(float degrees, bool turnRight);

MPU6050 mpu(Wire);
static int activeSda = -1;
static uint8_t gyroSda = Board::sda;
// MPU gyro range 3 is +/-2000 deg/s, including during full-power pivots.
constexpr uint8_t GYRO_RANGE = 3;
constexpr float GYRO_LSB_PER_DPS = 16.4f;
static float routeTargetYaw = NAN;
static float leftTurnYawSign = 0.0f;
static float lastTurnErrorYaw = 0.0f;

static bool selectI2cPins(uint8_t sda)
{
  if (activeSda == sda)
    return true;
  if (activeSda >= 0 && !Wire.end())
    return false;
  activeSda = -1;
  const uint8_t scl = sda == Board::sda ? Board::scl : Board::sda;
  // The OLED and gyro can share these wires with opposite clock/data roles.
  // Send a STOP in the new orientation before attaching the I2C controller.
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, LOW);
  pinMode(sda, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, LOW);
  delayMicroseconds(5);
  digitalWrite(scl, HIGH);
  delayMicroseconds(5);
  digitalWrite(sda, HIGH);
  delayMicroseconds(5);
  if (Wire.begin(sda, scl, 100000)) {
    Wire.setTimeOut(10);
    activeSda = sda;
    return true;
  }
  return false;
}

static bool beginGyro()
{
  mpu.setAddress(Board::mpuAddress);
  for (uint8_t sda : {Board::sda, Board::scl}) {
    if (!selectI2cPins(sda))
      continue;
    Wire.beginTransmission(Board::mpuAddress);
    Wire.write(0x75); // WHO_AM_I
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(Board::mpuAddress, (uint8_t)1) != 1)
      continue;
    const int id = Wire.read();
    if (id == 0x68 || id == 0x70) { // MPU6050 and MPU6500
      gyroSda = sda;
      Serial.printf("Gyro ID 0x%02X on SDA %u\n", id, sda);
      return mpu.begin(GYRO_RANGE) == 0 &&
             mpu.readData(MPU6050_GYRO_CONFIG_REGISTER) == (GYRO_RANGE << 3);
    }
  }
  return false;
}

const int ENCODER_COUNTS_PER_WHEEL_LAP = 423;
const int MOTOR_SPEED_LIMIT = 100;
constexpr int CUBE_KICK_MENU = 11;
const unsigned long LINE_SEARCH_TIMEOUT_MS = 8000;
const unsigned long ENCODER_STALL_MS = 1000;

float yawAngle1 = 0, yawAngle2 = 0;
int direct_degree = 0;
int menunumber = 0, currentnumber = 0, lastnumber = 0;
int port1 = -1, port2 = -1, port3 = -1, port4 = -1;
int ref1 = 256, ref2 = 265, ref3 = 943, ref4 = 993;
int color_ref  = 485;
bool initialized = false;
bool cubeReady = false;
bool AngleDebug = true;
const char *startupFault = nullptr;
const char *routeFault = nullptr;
void showAngleDebug(float yaw);
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;
volatile long right_wheel_pulse_count = 0, left_wheel_pulse_count = 0;

struct MotionFault
{
  const char *reason;
};

constexpr ledc_mode_t pwmMode = LEDC_HIGH_SPEED_MODE;
constexpr uint8_t drivePins[] = {Board::leftForward, Board::leftReverse, Board::rightForward, Board::rightReverse};
constexpr ledc_timer_t driveTimer = LEDC_TIMER_1;
constexpr uint8_t driveChannelOffset = 4;
static bool pwmReady = false;
static int lastCommand[2] = {0, 0};
static unsigned long motorKickStartedAt[2] = {0, 0};
static constexpr int MOTOR_START_KICK_PERCENT = 32;
static constexpr unsigned long MOTOR_START_KICK_MS = 120;

static bool setupTimer(ledc_timer_t timer, ledc_timer_bit_t bits, uint32_t hz)
{
  ledc_timer_config_t config{};
  config.speed_mode = pwmMode;
  config.timer_num = timer;
  config.duty_resolution = bits;
  config.freq_hz = hz;
  config.clk_cfg = LEDC_AUTO_CLK;
  return ledc_timer_config(&config) == ESP_OK;
}

static bool attachOutput(uint8_t pin, ledc_channel_t channel, ledc_timer_t timer)
{
  ledc_channel_config_t config{};
  config.gpio_num = pin;
  config.speed_mode = pwmMode;
  config.channel = channel;
  config.timer_sel = timer;
  return ledc_channel_config(&config) == ESP_OK;
}

static bool writeDuty(ledc_channel_t channel, unsigned ticks)
{
  return ledc_set_duty(pwmMode, channel, ticks) == ESP_OK && ledc_update_duty(pwmMode, channel) == ESP_OK;
}

void stopDrive()
{
  for (unsigned i = 0; i < sizeof(drivePins); ++i)
  {
    if (ledc_stop(pwmMode, static_cast<ledc_channel_t>(i + driveChannelOffset), 0) != ESP_OK)
    {
      pwmReady = false;
      digitalWrite(drivePins[i], LOW);
      pinMatrixOutDetach(drivePins[i], false, false);
    }
  }
  lastCommand[0] = lastCommand[1] = 0;
  motorKickStartedAt[0] = motorKickStartedAt[1] = 0;
}

bool beginDrive()
{
  for (uint8_t pin : drivePins)
  {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  pwmReady = setupTimer(driveTimer, LEDC_TIMER_8_BIT, 12000);
  for (unsigned i = 0; pwmReady && i < sizeof(drivePins); ++i)
    pwmReady = attachOutput(drivePins[i], static_cast<ledc_channel_t>(i + driveChannelOffset), driveTimer);
  stopDrive();
  return pwmReady;
}

bool writeDriveMotor(int motor, int signedPercent, bool useStartKick)
{
  if (!pwmReady || motor < 1 || motor > 2)
  {
    stopDrive();
    return false;
  }
  const unsigned index = motor - 1;
  const int speed = constrain(signedPercent, -100, 100);
  int &last = lastCommand[index];
  const unsigned long now = millis();
  if (speed == 0)
    motorKickStartedAt[index] = 0;
  else if (last == 0 || ((speed < 0) != (last < 0)))
    motorKickStartedAt[index] = now;

  int outputSpeed = speed;
  if (useStartKick && speed != 0 && now - motorKickStartedAt[index] < MOTOR_START_KICK_MS)
    outputSpeed = (speed < 0 ? -1 : 1) * max(abs(speed), MOTOR_START_KICK_PERCENT);

  if (outputSpeed == last)
    return true;
  const auto forward = static_cast<ledc_channel_t>(2 * (motor - 1) + driveChannelOffset);
  const auto reverse = static_cast<ledc_channel_t>(forward + 1);
  // Stop the inactive leg immediately, even when reversing between PWM edges.
  const auto inactive = outputSpeed < 0 ? forward : reverse;
  const auto active = outputSpeed < 0 ? reverse : forward;
  const unsigned ticks = (abs(outputSpeed) * 255 + 50) / 100;
  if (ledc_stop(pwmMode, inactive, 0) != ESP_OK || !writeDuty(active, ticks))
  {
    pwmReady = false;
    stopDrive();
    return false;
  }
  last = outputSpeed;
  return true;
}

static void waitDuringRoute(unsigned long ms)
{
  if (isfinite(routeTargetYaw))
    holdDriveFor(ms);
  else
    delay(ms);
}

void ao()
{
  stopDrive();
  waitDuringRoute(50);
}

void abortMotion(const char *reason)
{
  stopDrive();
  routeTargetYaw = NAN;
  lastTurnErrorYaw = 0.0f;
  throw MotionFault{reason};
}

void checkLineSearchTime(unsigned long startedAt)
{
  if (millis() - startedAt >= LINE_SEARCH_TIMEOUT_MS)
    abortMotion("Line search timed out");
}

void requireFrontSensors()
{
  if (!Board::p1 || !Board::p2)
    abortMotion("Assign P1/P2 GPIOs");
}

void requireRearSensors()
{
  if (!Board::p3 || !Board::p4)
    abortMotion("Assign P3/P4 GPIOs");
}

void requireEncoders()
{
  if (!Board::encoderLeft || !Board::encoderRight)
    abortMotion("Assign encoder GPIOs");
}

void requireCubeServo()
{
  if (!Board::cubeServo)
    abortMotion("Assign cube servo GPIO");
  if (!cubeReady)
    abortMotion("Servo PWM init failed");
}

int sw1() { return digitalRead(Board::sw1); }
int SW1_legacy() { return sw1(); }
int sw1_ok() { return sw1(); }
void openkb_sw1()
{
  while (sw1() == HIGH)
    delay(1);
}
void openkb_ok() { openkb_sw1(); }

static void setupInput(uint8_t pin)
{
  if (pin)
    pinMode(pin, pin < 34 ? INPUT_PULLUP : INPUT);
}

void IRAM_ATTR right_wheel_pulse()
{
  portENTER_CRITICAL_ISR(&encoderMux);
  ++right_wheel_pulse_count;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR left_wheel_pulse()
{
  portENTER_CRITICAL_ISR(&encoderMux);
  ++left_wheel_pulse_count;
  portEXIT_CRITICAL_ISR(&encoderMux);
}

static void resetWheelEncoderCounts()
{
  portENTER_CRITICAL(&encoderMux);
  left_wheel_pulse_count = right_wheel_pulse_count = 0;
  portEXIT_CRITICAL(&encoderMux);
}

static void readWheelEncoderCounts(long &left, long &right)
{
  portENTER_CRITICAL(&encoderMux);
  left = left_wheel_pulse_count;
  right = right_wheel_pulse_count;
  portEXIT_CRITICAL(&encoderMux);
}

void setup()
{
  const bool driveReady = beginDrive();
  Serial.begin(115200);
  setupInput(Board::sw1);
  analogReadResolution(12);
  for (uint8_t pin : {Board::knob, Board::p1, Board::p2, Board::p3, Board::p4})
    if (pin)
      pinMode(pin, INPUT);

  if (Board::encoderLeft)
  {
    setupInput(Board::encoderLeft);
    attachInterrupt(digitalPinToInterrupt(Board::encoderLeft), left_wheel_pulse, RISING);
  }
  if (Board::encoderRight)
  {
    setupInput(Board::encoderRight);
    attachInterrupt(digitalPinToInterrupt(Board::encoderRight), right_wheel_pulse, RISING);
  }
  cubeReady = beginCubeServo();

  const bool busReady = selectI2cPins(Board::sda);
  const bool displayReady = busReady && beginDisplay();
  if (!driveReady)
    startupFault = "Motor PWM init failed";
  else if (!busReady)
    startupFault = "I2C bus init failed";
  else if (!displayReady)
    startupFault = "OLED missing or failed";
  else if (Board::cubeServo && !cubeReady)
    startupFault = "Servo PWM init failed";
  else
  {
    if (!beginGyro())
    {
      startupFault = "Gyro init failed";
    }
    else
    {
      showScreen("Calibrating gyro", "Keep robot still");
      delay(1000);
      if (selectI2cPins(gyroSda)) {
        mpu.calcOffsets(true, true);
        delay(220);
        if (!calibrateYaw())
          startupFault = "Gyro sample failed";
      } else {
        startupFault = "Gyro bus failed";
      }
    }
  }
  initialized = startupFault == nullptr;
  if (startupFault)
  {
    stopDrive();
    showScreen("Startup fault", startupFault);
    Serial.println(startupFault);
  }
}

static void checkMenuHardware(int selected)
{
  if (startupFault)
    abortMotion(startupFault);
  if (selected == 2 || selected == 3 || selected == 4 || selected == 6 ||
      selected == 7 || selected == 10)
    requireEncoders();
  if (selected == 2 || selected == 3 || selected == 4 || selected == 7 ||
      selected == 10)
    requireFrontSensors();
  if (selected == 3 || selected == 4 || selected == 10)
    requireRearSensors();
  if (selected == 2 || selected == 4 || selected == 10)
    requireCubeServo();
}

void loop()
{
  const int knob = analogRead(Board::knob);
  const int selectedMenu = knob * (CUBE_KICK_MENU + 1) / 4096;
  static int lastMenu = -1;
  static bool showSensors = false;

  if (selectedMenu != lastMenu)
  {
    lastMenu = selectedMenu;
    showSensors = false;
    routeFault = nullptr;
    Serial.print("menu : ");
    Serial.println(selectedMenu);
  }

  const bool buttonDown = sw1() == LOW;
  // A button held at startup or after a run must be released before starting again.
  static bool lastButtonDown = buttonDown;
  static bool buttonWasDown = buttonDown;
  static unsigned long buttonChangedAt = millis();

  if (buttonDown != lastButtonDown)
  {
    lastButtonDown = buttonDown;
    buttonChangedAt = millis();
  }

  if (buttonDown != buttonWasDown && millis() - buttonChangedAt >= 20)
  {
    buttonWasDown = buttonDown;
    if (buttonWasDown)
    {
      routeFault = nullptr;
      try
      {
        if (selectedMenu >= 2 && selectedMenu < CUBE_KICK_MENU)
        {
          checkMenuHardware(selectedMenu);
          showScreen("Running", menuName(selectedMenu));
          if (!zeroYaw())
            abortMotion("Gyro sample failed");
        }
        switch (selectedMenu)
        {
        case 1:
          showSensors = !showSensors;
          break;
        case 2:
          color_green();
          break;
        case 3:
          wang1();
          break;
        case 4:
          program4();
          break;
        case 5:
          turncompass_RR(70);
          break;
        case 6:
          encoderRun();
          break;
        case 7:
          linestop();
          break;
        case 8:
          left_turn();
          break;
        case 9:
          right_turn();
          break;
        case 10:
          mainProgram();
          break;
        case CUBE_KICK_MENU:
          requireCubeServo();
          showScreen("Kicking cube", "Servo active");
          wang1();
          break;
        }
      }
      catch (const MotionFault &fault)
      {
        routeFault = fault.reason;
        Serial.print("Route stopped: ");
        Serial.println(fault.reason);
      }
    }
  }

  if (showSensors)
    readport_matrix();
  else if (routeFault || (startupFault && selectedMenu != CUBE_KICK_MENU))
    showScreen("Stopped", routeFault ? routeFault : startupFault);
  else
    Item(selectedMenu);

  if (initialized)
    updateCompass();
  delay(5);
}

void Item(int selectedMenu)
{
  switch (selectedMenu)
  {
  case 0:
    msg_MENU();
    break;
  case 1:
    msg111();
    break;
  case 2:
    msg222();
    break;
  case 3:
    msg333();
    break;
  case 4:
    msg444();
    break;
  case 5:
    msg555();
    break;
  case 6:
    msg666();
    break;
  case 7:
    msg777();
    break;
  case 8:
    msg888();
    break;
  case 9:
    msg999();
    break;
  case 10:
    msg10();
    break;
  case CUBE_KICK_MENU:
    showScreen(menuName(selectedMenu), "Press SW1 to kick");
    break;
  }
}

static int readLight(uint8_t pin, bool front)
{
  if (!pin)
    return -1;

  if (pin == Board::p2)
    return digitalRead(pin) == LOW ? 0 : 1023;

  const int raw = analogRead(pin);
  return front ? raw >> 2 : raw;
}

void readport()
{
  port1 = readLight(Board::p1, true);
  port2 = readLight(Board::p2, true);
  port3 = readLight(Board::p3, false);
  port4 = readLight(Board::p4, false);
}

void linestop()
{
  requireFrontSensors();
  resetWheelEncoderCounts();
  resetEncoderPID();
  const unsigned long startedAt = millis();
  int blackStableCount = 0;

  do
  {
    delay(.25);
    readport();
    checkLineSearchTime(startedAt);
    runHeadingPID(50);

    if (port1 < ref1 && port2 < ref2 || port1 < color_ref && port2 < color_ref)
      blackStableCount++;
    else
      blackStableCount = 0;
  } while (blackStableCount < 3);
  ao();
  //runfd(-30, -30);
  //holdDriveFor(100);

  goback_encoder(165);
  ao();
}

///////////////////////////////////////////////////////////////////////////////

void testtime(int time_act)
{
  unsigned long last1 = millis(); // เก็บค่าเวลา millis() ล่าสุดไว้ในตัวแปร last1

  while (1)
  {
    unsigned long currentMillis = millis(); // เก็บค่า millis() ปัจจุบันไว้ในตัวแปร currentMillis

    if (currentMillis - last1 >= time_act)
    {
      last1 = currentMillis; // ปรับค่า last1 เป็นค่า currentMillis เพื่อบันทึกเวลาล่าสุดที่ทำงาน

      runfd(0, 0); // หยุดการเคลื่อนที่หุ่นยนต์

      Serial.print("Time elapsed: ");
      Serial.print(time_act);
      Serial.println(" ms");

      break; // ออกจากลูป while
    }
    else
    {
      linestop(); // เรียกใช้ฟังก์ชัน linestop() หยุดการทำงานของหุ่นยนต์เมื่อเจอเส้นดำ
    }
  }

  ao(); // หยุดการทำงานของอุปกรณ์
}

bool runMotorSigned(int motor, int speed, bool useStartKick)
{
  if (!initialized)
    abortMotion(startupFault ? startupFault : "Drive not initialized");
  if (!writeDriveMotor(motor, speed, useStartKick))
    abortMotion("Motor PWM failed");
  return true;
}

void runfd(int motor1, int motor2) /// Signed speed: positive forward, negative reverse.
{
  runMotorSigned(1, motor1, true);
  runMotorSigned(2, motor2, true);
}

/////////////////////////////////
static void holdDriveFor(unsigned long durationMs)
{
  const unsigned long start = millis();
  while (millis() - start < durationMs)
  {
    if (!updateCompass())
      abortMotion("Gyro read failed");
    const unsigned long elapsed = millis() - start;
    if (elapsed < durationMs)
      delay(min(5UL, durationMs - elapsed));
  }
}

void LL() // เลี้ยวซ้าย   90 องศา
{

  ao();
  runfd(-50, 50);
  holdDriveFor(250); //(210)
  ao();
}
//////////////////////////////////

void LL_bigfoot() // เลี้ยวซ้าย   90 องศา
{

  ao();
  runfd(-50, 50);
  holdDriveFor(500); //(210)
  ao();
}

void RR() // เลี้ยวซ้าย   90 องศา
{

  ao();
  runfd(50, -50);
  holdDriveFor(295); // 270
  ao();
}
//////////////////////////////////

void black_stop() /////วิ่งถอยหลัง เจอเส้นดำจะหยุด และตั้งลำ
{
  requireRearSensors();
  ao();
  const unsigned long startedAt = millis();
  resetEncoderPID();
  while (1)
  {
    checkLineSearchTime(startedAt);
    readport();
    if ((port3 > ref3) && (port4 > ref4))
    {
      runHeadingPID(-60);
    }
    else if ((port3 < ref3) && (port4 < ref4))
    {
      runfd(0, 0);
      delay(10);
      runfd(40, 41);
      holdDriveFor(50);
      ao();
      break;
    }
    else if ((port3 < ref3) || (port4 < ref4))
    {
      runfd(0, 0);
      runfd(40, 41);
      holdDriveFor(200);
      ao();

      bool reversingStraight = false;
      while (1) // ตั้งลำ
      {
        checkLineSearchTime(startedAt);
        readport();
        if ((port3 > ref3) && (port4 > ref4))
        {
          if (!reversingStraight)
          {
            resetEncoderPID();
            reversingStraight = true;
          }
          runHeadingPID(-60);
        }
        else if ((port3 < ref3) && (port4 > ref4))
        {
          reversingStraight = false;
          runfd(10, -60);
        }
        else if ((port3 > ref3) && (port4 < ref4))
        {
          reversingStraight = false;
          runfd(-60, 10);
        }
        else if ((port3 < ref3) && (port4 < ref4))
        {
          runfd(0, 0);
          ao();
          break;
        }
      }
      resetEncoderPID();
    }
  }
  ao();
}
