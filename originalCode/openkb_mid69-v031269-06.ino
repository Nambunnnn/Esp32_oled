#include <iKB-1.h>
#include <Wire.h>
#include <SPI.h>
// #include <Servo.h> // ผนวกไลบรารี่
// #include <MPU6050_tockn.h>    // ผนวกไลบรารี่เข็มทิศ
#include <MPU6050_light.h> // ผนวกไลบรารี่เข็มทิศ
MPU6050 mpu(Wire);         // compass

#include "openkb_switch_sw1_or_gpio23.h"
#include <Adafruit_GFX.h>
#include "Adafruit_LEDBackpack.h"
Adafruit_8x16minimatrix matrix = Adafruit_8x16minimatrix();

void LL_encoder(); // ประกาศล่วงหน้าสำหรับแท็บ .ino อื่น
void runfd(int motor1, int motor2);
void resetEncoderPID();
void resetHeadingPID(float targetYaw);
void runEncoderPID(int baseSpeed);
void runHeadingPID(int baseSpeed);
void turnGyroDegrees(float degrees, bool turnRight);

///////  ตัวแปร สวิตช์ sw3  /////////////////////////////////////
#define _sw3 23
#define BUTTON_PIN3 23 // switch 3
////////////switch sw3 =====================================

// =========================
// CONFIG
// =========================
const int BUTTON_PIN23 = 23;            // buttonPin
const unsigned long debounceDelay = 30; // ms
bool triggerFlag = false;
// =========================
// VARIABLES
// =========================
bool buttonState = HIGH;     // สถานะนิ่งของปุ่ม
bool lastButtonState = HIGH; // สถานะรอบก่อน
unsigned long lastDebounceTime = 0;

////////////////////////sound buzzer///////////////////////////////
// #include <Tone32.h>
// #define BUZZER_PIN 13  //กำหนดขาของลำโพง buzzer ที่ต่ออยู่
// #define BUZZER_CHANNEL 0

/////////////////////////////////////////////////////////////////////

unsigned long last1 = 0;

////////////////////////compass////////////////////////

// MPU6050 mpu6050(Wire);  //compass
float yawAngle1 = 0;
float yawAngle2 = 0;
int direct_degree = 0;
int menunumber = 0;
int currentnumber = 0;
int lastnumber = 0;
int shownumber = 0;

////////////Encoder//////////////
#define ENC_IN_RIGHT_A 18 // 34  //18
#define ENC_IN_LEFT_A 19  // 35  //19

volatile long right_wheel_pulse_count = 0; // เก็บค่าการหมุนของล้อ
volatile long left_wheel_pulse_count = 0;

// Encoder calibration: one wheel revolution produces 286 rising-edge pulses.
const int ENCODER_COUNTS_PER_WHEEL_LAP = 286;
const int MOTOR_SPEED_LIMIT = 100;

////////////////////////////////////////////////////////////////////////////
// ประกาศตัวแปรสำหรับจัดการเวลา
unsigned long last_time = 0;
unsigned long previousTime = millis();

int menu = 1;
// ประกาศตัวแปรสำหรับจัดการเวลา การแสดงผลทาง dot matrix
unsigned long previousMillis = 0; // เก็บค่าเวลาเริ่มต้น
const long SCROLL_DELAY = 30;     // ระยะเวลาที่ต้องการ (เดิมใช้ delay 30)
int8_t xPos = 7;                  // ตำแหน่งเริ่มต้นของข้อความ
bool needsUpdate = true;          // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา

/////////////////port light sensor//////////////
int port1 = 0;
int port2 = 1;
int port3 = 2;
int port4 = 3;

// int port5=4;

////////////////ค่าอ้างอิงที่ใช้แทรกเส้นของแต่ละพอร์ต//////////////////////
int ref1 = 589; // ref1=589;
int ref2 = 553; // ref2=553;
int ref3 = 2700;
int ref4 = 2700;

int ref5 = 500;

///////////////////////////////เชื่อมมต่อ บอร์ด ikb1  ///////////////////////////////
iKB_1 ikb(&Wire1);

//////////////////////////////////////////////////////////////////////////////////////////

/////////////stop all motor 200 ms  ////////////
void ao()
{
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0);
  delay(50);
}

// All menu routes run synchronously on the Arduino loop task.
struct MotionFault
{
  const char *reason;
};

void abortMotion(const char *reason)
{
  ao();
  throw MotionFault{reason};
}

const unsigned long LINE_SEARCH_TIMEOUT_MS = 8000;
const unsigned long ENCODER_STALL_MS = 1000;

void checkLineSearchTime(unsigned long startedAt)
{
  if (millis() - startedAt >= LINE_SEARCH_TIMEOUT_MS)
    abortMotion("Line search timed out");
}

/////////////switch  sw3 ////////////////////////
// int sw3(){    //  // switch 3
//   pinMode(_sw3,INPUT_PULLUP);
//   return digitalRead(_sw2);
// }

//////////////////==============================

void setup()
{

  Serial.begin(115200);
  Wire.begin();
  Wire1.begin(4, 5); /////เชื่อมมต่อ บอร์ด ikb1
  ikb.begin();       /////เชื่อมมต่อ บอร์ด ikb1
  // pinMode(BUTTON_PIN23, INPUT_PULLUP);
  pinMode(_sw3, INPUT_PULLUP);

  ////////////////////Compass///////////////////
  ////Old Compass //// เข็มทิศเดิม
  /* mpu6050.begin();      ///compass start
   mpu6050.calcGyroOffsets(true);
   yawAngle1 = mpu6050.getAngleZ();
   //yawAngle1 = 0;

   */

  /////////เข็มทิศใหม่//////////

  byte status = mpu.begin(1); // +/-500 degrees per second
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while (status != 0)
  {
  } // stop everything if could not connect to MPU6050

  Serial.println(F("Calculating offsets, do not move MPU6050"));
  ao();
  delay(1000);
  mpu.calcOffsets(true, true); // gyro and accelero
  Serial.println("Done!\n");
  direct_degree = 1000;
  delay(220);
  calibrateYaw();
  /////////////////////show  text massage////////////////////////////////////////////
  matrix.begin(0x70); // pass in the address

  ////////////////////Encoder//////////////////////////////////////

  // Set pin states of the encoder
  pinMode(ENC_IN_RIGHT_A, INPUT_PULLUP);
  pinMode(ENC_IN_LEFT_A, INPUT_PULLUP);
  // Every time the pin goes high, this is a pulse
  attachInterrupt(digitalPinToInterrupt(ENC_IN_RIGHT_A), right_wheel_pulse, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_IN_LEFT_A), left_wheel_pulse, RISING);

  //////////////////////////////////////////////////////////////////////////////////

  ///////////////////For Test Program/////////////////////
  // linestop();
  // runcompass(3500);  //delay(1200);  no work no stop

} // end setup

void loop()
{
  const int knob = constrain(analogRead(25), 0, 4095);
  const int selectedMenu = knob * 11 / 4096;
  static int lastMenu = -1;
  static bool showSensors = false;

  if (selectedMenu != lastMenu)
  {
    lastMenu = selectedMenu;
    showSensors = false;
    xPos = 0;
    needsUpdate = true;
    Serial.print("menu : ");
    Serial.println(selectedMenu);
  }

  const bool buttonDown = sw1() == LOW || sw2() == LOW;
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
      matrix.setRotation(0);
      try
      {
        if (selectedMenu >= 2)
          calibrateYaw();
        switch (selectedMenu)
        {
          case 1: showSensors = !showSensors; break;
          case 2: color_green(); break;
          case 3: Line_L_backstop(); break;
          case 4: program4(); break;
          case 5: turncompass_RR(70); break;
          case 6: encoderRun(); break;
          case 7: linestop(); break;
          case 8: left_turn(); break;
          case 9: right_turn(); break;
          case 10: mainProgram(); break;
        }
      }
      catch (const MotionFault &fault)
      {
        Serial.print("Route stopped: ");
        Serial.println(fault.reason);
      }
      xPos = 0;
      needsUpdate = true;
    }
  }

  if (showSensors)
    readport_matrix();
  else
    Item(selectedMenu);

  updateCompass();
  delay(5);
}

void Item(int selectedMenu)
{
  switch (selectedMenu)
  {
    case 0: msg_MENU(); break;
    case 1: msg111(); break;
    case 2: msg222(); break;
    case 3: msg333(); break;
    case 4: msg444(); break;
    case 5: msg555(); break;
    case 6: msg666(); break;
    case 7: msg777(); break;
    case 8: msg888(); break;
    case 9: msg999(); break;
    case 10: msg10(); break;
  }
}

void readport()
{
  port1 = ikb.analogRead(0); // เดิม  1
  port2 = ikb.analogRead(1);
  port3 = analogRead(32);
  port4 = analogRead(33);
}

//////////////////////////Encoder Wheel /////////////////////////////////
void right_wheel_pulse()
{
  right_wheel_pulse_count++;
}

void left_wheel_pulse()
{
  left_wheel_pulse_count++;
}
////////////////////////////////////////////////
void linestop()
{
  readport();
  updateCompass();
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetHeadingPID(getCompassYaw());
  const unsigned long startedAt = millis();
  int blackStableCount = 0;

  do
  {
    readport();
    checkLineSearchTime(startedAt);
    runHeadingPID(45);

    if (port1 < ref1 && port2 < ref2)
      blackStableCount++;
    else
      blackStableCount = 0;
  } while (blackStableCount < 3);

  ikb.motor(1, 2, 30);
  ikb.motor(2, 2, 30);
  delay(100);

  goback_encoder(50);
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

bool runMotorSigned(int motor, int speed)
{
  speed = constrain(speed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  const int direction = (speed < 0) ? 2 : 1;
  return ikb.motor(motor, direction, abs(speed));
}

void runfd(int motor1, int motor2) /// Signed speed: positive forward, negative reverse.
{
  runMotorSigned(1, motor1);
  runMotorSigned(2, motor2);
}

/////////////////////////////////
void LL() // เลี้ยวซ้าย   90 องศา
{

  ao();
  ikb.motor(1, 2, 50);
  ikb.motor(2, 1, 50);
  delay(250); //(210)
  ao();
}
//////////////////////////////////

void LL_bigfoot() // เลี้ยวซ้าย   90 องศา
{

  ao();
  ikb.motor(1, 2, 50);
  ikb.motor(2, 1, 50);
  delay(500); //(210)
  ao();
}

void RR() // เลี้ยวซ้าย   90 องศา
{

  ao();
  ikb.motor(1, 1, 50);
  ikb.motor(2, 2, 50);
  delay(295); // 270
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
    checkLineSearchTime(startedAt);
    readport();
    if ((port3 > ref3) && (port4 > ref4))
    {
      runHeadingPID(-28);
    }
    else if ((port3 < ref3) && (port4 < ref4))
    {
      ikb.motor(1, 1, 0);
      ikb.motor(2, 1, 0);
      delay(10);
      ikb.motor(1, 1, 40);
      ikb.motor(2, 1, 41);
      delay(50);
      ao();
      break;
    }
    else if ((port3 < ref3) || (port4 < ref4))
    {
      ikb.motor(1, 1, 0);
      ikb.motor(2, 1, 0);
      ikb.motor(1, 1, 40);
      ikb.motor(2, 1, 41);
      delay(200);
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
          runHeadingPID(-50);
        }
        else if ((port3 < ref3) && (port4 > ref4))
        {
          reversingStraight = false;
          ikb.motor(1, 1, 10);
          ikb.motor(2, 2, 20);
        }
        else if ((port3 > ref3) && (port4 < ref4))
        {
          reversingStraight = false;
          ikb.motor(1, 2, 30);
          ikb.motor(2, 1, 10);
        }
        else if ((port3 < ref3) && (port4 < ref4))
        {
          ikb.motor(1, 1, 0);
          ikb.motor(2, 1, 0);
          ao();
          break;
        }
      }
      resetEncoderPID();
    }
  }
  ao();
}

//////////////////////  ==  sw3    =//////////////
// ตัวอย่าง state ที่ถูกสั่งด้วยปุ่ม

// =========================
// SETUP
// =========================
/*
void setup() {
  Serial.begin(115200);
  pinMode(buttonPin, INPUT_PULLUP);

  Serial.println("Short-Press Button System Ready (GPIO23)");
}
   */
// =========================
// LOOP
// =========================
/*
void loop() {
handleShortPress();

// ตัวอย่าง: ทำงานเมื่อมีการกดปุ่มสั้น
if (triggerFlag) {
triggerFlag = false;   // เคลียร์แฟลกหลังใช้งาน

runProgramOnce();
}
}
  */
// =========================
// SHORT PRESS HANDLER
// =========================
bool sw3()
{
  bool reading = digitalRead(BUTTON_PIN23);
  bool shortPressDetected = false;

  if (reading != lastButtonState)
  {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > debounceDelay)
  {
    if (reading != buttonState)
    {
      buttonState = reading;

      // HIGH → LOW = short press
      if (buttonState == LOW)
      {
        shortPressDetected = true;
      }
    }
  }

  lastButtonState = reading;
  return shortPressDetected;
}

// =========================
// ACTION ON SHORT PRESS
// =========================
void onShortPress()
{
  Serial.println("Short Press Detected!");

  // ตั้งแฟลกเพื่อสั่งงานโปรแกรมอื่น
  triggerFlag = true;
}

// =========================
// EXAMPLE PROGRAM
// =========================
void runProgramOnce()
{
  Serial.println("Running Program Once...");
  Serial.println(sw3());

  // ใส่คำสั่งจริงของคุณที่นี่
  // เช่น startRobot();
  // หรือ changeMode();

  delay(100); // กันสแปม log
}

//////////////////========สิ้นสุด ตัวอย่าง sw3 =============================

void switch3()
{
  int buttonState = digitalRead(_sw3);
  // แสดงผลสถานะของปุ่มบน Serial Monitor
  Serial.println(buttonState);
}
