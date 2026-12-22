#include <Arduino.h>
#include <ModelProPlus.h>
#include <MPU6050_light.h>
#include <setjmp.h>
#include <util/atomic.h>

namespace Board
{
  constexpr uint8_t sw1 = 29, knob = A15;
  constexpr uint8_t p1 = A0, p2 = A5, p3 = A2, p4 = A3;
  constexpr uint8_t motors[] = {18, 2, 19, 3};
  constexpr uint8_t encoders[] = {18, 2, 19, 3};
  constexpr bool hasEncoder[] = {false, true, false, true};
  constexpr int8_t forwardPolarity[] = {1, 1, 1, 1};
  constexpr float speedScale[] = {1.0f, 1.0f, 0.5f, 1.0f};
  constexpr bool cubeServoEnabled = true;
  constexpr uint8_t cubeServo = SV1pin;
}

const int ENCODER_COUNTS_PER_WHEEL_LAP = 220; // M2 and M4 pulses per calibration lap.
const int TURN_COUNTS_PER_90 = 220;
const int MOTOR_SPEED_LIMIT = 100;
const int CUBE_KICK_MENU = 11;
const unsigned long LINE_SEARCH_TIMEOUT_MS = 8000;
const unsigned long ENCODER_STALL_MS = 1000;

const char *menuName(int item);

MPU6050 mpu(Wire);
bool gyroReady = false, cubeReady = false, initialized = false;
bool AngleDebug = true;
const char *startupFault = nullptr;
const char *routeFault = nullptr;
int menunumber = 0, currentnumber = 0, lastnumber = 0;
int port1 = 0, port2 = 0, port3 = 0, port4 = 0;
// The old rear sensors used 12-bit ADC units. All four Pro+ inputs are 10-bit.
int ref1 = 428, ref2 = 428, ref3 = 428, ref4 = 428, color_ref = 725;
float yawAngle1 = 0, yawAngle2 = 0;
int direct_degree = 0;

// AVR builds without C++ exceptions. All blocking route calls share the
// button handler's recovery point. No ISR or startup routine jumps here.
static jmp_buf routeExit;
static volatile long wheelPulses[4] = {};
static int wheelCommand[4] = {};
static long lastWheelCount[4] = {};
static unsigned long lastWheelProgress[4] = {};

void pulseM1() { ++wheelPulses[0]; }
void pulseM2() { ++wheelPulses[1]; }
void pulseM3() { ++wheelPulses[2]; }
void pulseM4() { ++wheelPulses[3]; }

static void readWheelPulses(long *counts)
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    for (uint8_t i = 0; i < 4; ++i)
      counts[i] = wheelPulses[i];
  }
}

static void resetWheelEncoderCounts()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    for (uint8_t i = 0; i < 4; ++i)
      wheelPulses[i] = 0;
  }
  for (uint8_t i = 0; i < 4; ++i)
  {
    lastWheelCount[i] = 0;
    lastWheelProgress[i] = millis();
  }
}

static void readWheelEncoderCounts(long &left, long &right)
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
  {
    left = wheelPulses[1];
    right = wheelPulses[3];
  }
}

void stopDrive()
{
  for (uint8_t i = 0; i < 4; ++i)
  {
    motor(Board::motors[i], 0);
    wheelCommand[i] = 0;
  }
}

void ao()
{
  stopDrive();
  delay(50);
}

void abortMotion(const char *reason)
{
  stopDrive();
  routeFault = reason;
  Serial.println(reason);
  longjmp(routeExit, 1);
}

static void checkWheelProgress()
{
  static const char *const faults[] = {"M1 encoder stalled", "M2 encoder stalled",
                                       "M3 encoder stalled", "M4 encoder stalled"};
  const unsigned long now = millis();
  long counts[4];
  readWheelPulses(counts);
  for (uint8_t i = 0; i < 4; ++i)
  {
    if (!Board::hasEncoder[i] || wheelCommand[i] == 0 || counts[i] != lastWheelCount[i])
    {
      lastWheelCount[i] = counts[i];
      lastWheelProgress[i] = now;
    }
    else if (now - lastWheelProgress[i] >= ENCODER_STALL_MS)
    {
      abortMotion(faults[i]);
    }
  }
}

static void setWheel(uint8_t i, int speed)
{
  speed = constrain(speed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  const int scaled = (int)lroundf(speed * Board::speedScale[i]);
  if (scaled != wheelCommand[i])
  {
    motor(Board::motors[i], scaled * Board::forwardPolarity[i]);
    wheelCommand[i] = scaled;
  }
}

static void commandWheels(int left, int right)
{
  setWheel(0, left);
  setWheel(1, left);
  setWheel(2, right);
  setWheel(3, right);
}

void runfd(int left, int right)
{
  checkWheelProgress();
  commandWheels(left, right);
}

void runfdWithoutStallCheck(int left, int right)
{
  commandWheels(left, right);
}

void checkLineSearchTime(unsigned long startedAt)
{
  if (millis() - startedAt >= LINE_SEARCH_TIMEOUT_MS)
    abortMotion("Line search timed out");
}

void requireCubeServo()
{
  if (Board::cubeServoEnabled && !cubeReady)
    abortMotion("Servo init failed");
}

int sw1() { return digitalRead(Board::sw1); }

void setup()
{
  stopDrive();
  Serial.begin(115200);
  pinMode(Board::sw1, INPUT_PULLUP);
  const uint8_t analogPins[] = {Board::knob, Board::p1, Board::p2, Board::p3, Board::p4};
  for (uint8_t pin : analogPins)
    pinMode(pin, INPUT);
  void (*const onPulse[])() = {pulseM1, pulseM2, pulseM3, pulseM4};
  for (uint8_t i = 0; i < 4; ++i)
  {
    if (Board::hasEncoder[i])
    {
      const int interruptNumber = digitalPinToInterrupt(Board::encoders[i]);
      if (interruptNumber == NOT_AN_INTERRUPT)
      {
        Serial.print("M");
        Serial.print(i + 1);
        Serial.print(" encoder pin D");
        Serial.print(Board::encoders[i]);
        Serial.println(" has no interrupt");
        continue;
      }

      pinMode(Board::encoders[i], INPUT_PULLUP);
      attachInterrupt(interruptNumber, onPulse[i], RISING);
      Serial.print("M");
      Serial.print(i + 1);
      Serial.print(" encoder D");
      Serial.print(Board::encoders[i]);
      Serial.print(" IRQ ");
      Serial.println(interruptNumber);
    }
  }
  cubeReady = beginCubeServo();
  Wire.begin(); // Mega hardware I2C: SDA D20, SCL D21.
  Wire.setClock(400000UL);
  Wire.setWireTimeout(10000, true);
  if (!beginDisplay())
    startupFault = "OLED missing or failed";
  else if (Board::cubeServoEnabled && !cubeReady)
    startupFault = "Servo init failed";
  initialized = startupFault == nullptr;
  if (initialized)
  {
    gyroReady = beginGyro();
    if (gyroReady)
    {
      showScreen("Calibrating gyro", "Keep robot still");
      delay(1000);
      mpu.calcOffsets(true, true);
      calibrateYaw();
    }
    showScreen("Friend Robot Pro+", gyroReady ? "Gyro + encoders" : "Encoder drive");
  }
  else
  {
    Serial.println(startupFault);
    showScreen("Startup fault", startupFault);
  }
}

void loop()
{
  const int knob = analogRead(Board::knob);
  const int selectedMenu = knob * (CUBE_KICK_MENU + 1) / 1024;
  static int lastMenu = -1;
  static bool showSensors = false;


  if (selectedMenu != lastMenu)
  {
    lastMenu = selectedMenu;
    showSensors = false;
    routeFault = nullptr;
    if (selectedMenu == 3)
      resetWheelEncoderCounts();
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
      if (setjmp(routeExit) == 0)
      {
        if (selectedMenu >= 2 && selectedMenu < CUBE_KICK_MENU && selectedMenu != 3)
        {
          if (startupFault)
            abortMotion(startupFault);
          showScreen("Running", menuName(selectedMenu));
          if (gyroReady)
            calibrateYaw();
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
          if (Board::cubeServoEnabled)
            showScreen("Kicking cube", "Servo active");
          wang1();
          break;
        }
      }
    }
  }

  if (showSensors)
    readport_matrix();
  else if (routeFault || (startupFault && selectedMenu != CUBE_KICK_MENU))
    showScreen("Stopped", routeFault ? routeFault : startupFault);
  else
    Item(selectedMenu);

  if (gyroReady)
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
    showScreen(menuName(selectedMenu), Board::cubeServoEnabled ? "Press SW1 to kick" : "Servo disabled");
    break;
  }
}

static int readAnalogSensor(uint8_t pin)
{
  // Match ModelProPlus::analog(): discard the first read so the AVR ADC mux settles.
  (void)analogRead(pin);
  return analogRead(pin);
}

void readport()
{
  port1 = readAnalogSensor(Board::p1);
  port2 = readAnalogSensor(Board::p2);
  port3 = readAnalogSensor(Board::p3);
  port4 = readAnalogSensor(Board::p4);
}

void linestop()
{
  readport();
  if (gyroReady)
    sampleCompass();
  resetWheelEncoderCounts();
  resetHeadingPID(getCompassYaw());
  const unsigned long startedAt = millis();
  int blackStableCount = 0;

  do
  {
    delay(1);
    readport();
    checkLineSearchTime(startedAt);
    runHeadingPID(60);

    if ((port1 < ref1 && port2 < ref2) || (port1 < color_ref && port2 < color_ref))
      blackStableCount++;
    else
      blackStableCount = 0;
  } while (blackStableCount < 3 && !encoderLapLimitReached());

  if (encoderLapLimitReached())
  {
    ao();
    return;
  }

  runfd(-30, -30);
  holdDriveFor(100);

  goback_encoder(120);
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

static void holdDriveFor(unsigned long durationMs)
{
  const unsigned long start = millis();
  while (millis() - start < durationMs)
  {
    checkWheelProgress();
    if (gyroReady && !sampleCompass())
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
  ao();
  const unsigned long startedAt = millis();
  resetEncoderPID();
  while (1)
  {
    if (encoderLapLimitReached())
    {
      ao();
      return;
    }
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
      runfd(40, 40);
      holdDriveFor(50);
      ao();
      break;
    }
    else if ((port3 < ref3) || (port4 < ref4))
    {
      runfd(0, 0);
      runfd(40, 40);
      holdDriveFor(200);
      ao();

      bool reversingStraight = false;
      while (1) // ตั้งลำ
      {
        if (encoderLapLimitReached())
        {
          ao();
          return;
        }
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
