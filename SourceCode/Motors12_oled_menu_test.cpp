// Independent Motor1/Motor2 test with OLED status for Massmore SKU-1015.
// Motor1 = GPIO27/26 and Motor2 = GPIO16/17 on the user's board.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

constexpr uint8_t kM1In1 = 27;
constexpr uint8_t kM1In2 = 26;
constexpr uint8_t kM2In1 = 16;
constexpr uint8_t kM2In2 = 17;
constexpr uint8_t kSwitchPin = 36;
constexpr uint8_t kVrPin = 34;  // Massmore onboard VR, according to vendor example.
constexpr uint8_t kSdaPin = 21;
constexpr uint8_t kSclPin = 22;
constexpr uint8_t kOledAddress = 0x3C;
constexpr uint8_t kScreenWidth = 128;
constexpr uint8_t kScreenHeight = 64;
constexpr uint16_t kPwmFrequencyHz = 12000;
constexpr uint8_t kPwmResolutionBits = 8;
constexpr uint32_t kRunTimeMs = 1500;
constexpr uint32_t kDebounceMs = 40;
constexpr uint32_t kLongPressMs = 80;
constexpr uint32_t kVrRefreshMs = 100;
constexpr uint8_t kMinSpeed = 80;
constexpr uint8_t kMaxSpeed = 220;
constexpr uint8_t kSpeedStep = 20;

struct MotorState {
  const char *name;
  uint8_t in1;
  uint8_t in2;
  uint8_t forwardChannel;
  uint8_t reverseChannel;
  bool running;
  bool forward;
  bool nextForward;
  uint32_t startedAt;

  MotorState(const char *motorName, uint8_t pin1, uint8_t pin2,
             uint8_t forwardPwmChannel, uint8_t reversePwmChannel)
      : name(motorName), in1(pin1), in2(pin2),
        forwardChannel(forwardPwmChannel), reverseChannel(reversePwmChannel),
        running(false), forward(true), nextForward(true), startedAt(0) {}
};

MotorState motor1{"M1", kM1In1, kM1In2, 0, 1};
MotorState motor2{"M2", kM2In1, kM2In2, 2, 3};
uint8_t motorSpeed = 160;
bool displayReady = false;
bool lastSwitchReading = HIGH;
bool stableSwitchState = HIGH;
uint32_t switchChangedAt = 0;
uint32_t pressStartedAt = 0;
bool longPressHandled = false;
MotorState *selectedMotor = &motor1;
uint16_t vrValue = 0;
uint32_t vrReadAt = 0;
Adafruit_SSD1306 display(kScreenWidth, kScreenHeight, &Wire, -1);

const char *stateText(const MotorState &motor) {
  if (!motor.running) return "STOP";
  return motor.forward ? "FWD" : "REV";
}

void updateDisplay() {
  if (!displayReady) return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("DC MOTOR TEST");
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);
  display.setCursor(0, 16);
  display.print("M1 ");
  display.print(stateText(motor1));
  display.print("  M2 ");
  display.println(stateText(motor2));
  display.setCursor(0, 31);
  display.print("M1 PWM: ");
  display.println(motor1.running ? motorSpeed : 0);
  display.print("M2 PWM: ");
  display.println(motor2.running ? motorSpeed : 0);
  display.setCursor(0, 55);
  display.print("VR:");
  display.print(vrValue);
  display.print(" SEL:");
  display.print(selectedMotor->name);
  display.print(" PWM=");
  display.println(motorSpeed);
  display.display();
}

void stopMotor(MotorState &motor) {
  ledcWrite(motor.forwardChannel, 0);
  ledcWrite(motor.reverseChannel, 0);
  motor.running = false;
  updateDisplay();
}

void stopAll() {
  stopMotor(motor1);
  stopMotor(motor2);
}

void runMotor(MotorState &motor, bool forward) {
  stopMotor(motor);
  delay(50);
  motor.forward = forward;
  motor.nextForward = !forward;
  ledcWrite(forward ? motor.forwardChannel : motor.reverseChannel, motorSpeed);
  motor.startedAt = millis();
  motor.running = true;
  updateDisplay();
  Serial.printf("%s %s, PWM %u/255, stops after %lu ms\n", motor.name,
                forward ? "forward" : "reverse", motorSpeed,
                static_cast<unsigned long>(kRunTimeMs));
}

void checkAutoStop(MotorState &motor) {
  if (motor.running && millis() - motor.startedAt >= kRunTimeMs) {
    stopMotor(motor);
    Serial.printf("%s stopped (time limit).\n", motor.name);
  }
}

void printHelp() {
  Serial.println("Motor test: M1 GPIO27/26, M2 GPIO16/17, baud 115200");
  Serial.println("M1: f=forward, r=reverse, s=stop");
  Serial.println("M2: F=forward, R=reverse, S=stop");
  Serial.println("a=stop both, +/-=change PWM, ?=help");
  Serial.println("VR GPIO34: left selects M1, right selects M2.");
  Serial.println("Board SW: hold 0.8 s to run the selected motor.");
  Serial.printf("Current PWM: %u/255\n", motorSpeed);
}

void setupMotor(MotorState &motor) {
  pinMode(motor.in1, OUTPUT);
  pinMode(motor.in2, OUTPUT);
  digitalWrite(motor.in1, LOW);
  digitalWrite(motor.in2, LOW);
  ledcSetup(motor.forwardChannel, kPwmFrequencyHz, kPwmResolutionBits);
  ledcSetup(motor.reverseChannel, kPwmFrequencyHz, kPwmResolutionBits);
  ledcAttachPin(motor.in1, motor.forwardChannel);
  ledcAttachPin(motor.in2, motor.reverseChannel);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(kSdaPin, kSclPin);
  displayReady = display.begin(SSD1306_SWITCHCAPVCC, kOledAddress);
  if (displayReady) display.setTextColor(SSD1306_WHITE);
  setupMotor(motor1);
  setupMotor(motor2);
  stopAll();
  pinMode(kVrPin, INPUT);
  vrValue = analogRead(kVrPin);
  selectedMotor = vrValue < 2048 ? &motor1 : &motor2;
  pinMode(kSwitchPin, INPUT);
  lastSwitchReading = digitalRead(kSwitchPin);
  stableSwitchState = lastSwitchReading;
  switchChangedAt = millis();
  delay(300);
  Serial.println("Both motors stopped at startup.");
  printHelp();
  updateDisplay();
}

void loop() {
  checkAutoStop(motor1);
  checkAutoStop(motor2);

  if (millis() - vrReadAt >= kVrRefreshMs) {
    vrReadAt = millis();
    vrValue = analogRead(kVrPin);
    MotorState *candidate = vrValue < 2048 ? &motor1 : &motor2;
    if (candidate != selectedMotor) {
      selectedMotor = candidate;
      Serial.printf("Selected %s by VR (raw=%u)\n", selectedMotor->name, vrValue);
      updateDisplay();
    }
  }

  const bool switchReading = digitalRead(kSwitchPin);
  if (switchReading != lastSwitchReading) {
    switchChangedAt = millis();
    lastSwitchReading = switchReading;
  }
  if (millis() - switchChangedAt >= kDebounceMs &&
      switchReading != stableSwitchState) {
    stableSwitchState = switchReading;
    if (stableSwitchState == LOW) {
      pressStartedAt = millis();
      longPressHandled = false;
    }
  }
  if (stableSwitchState == LOW && !longPressHandled &&
      millis() - pressStartedAt >= kLongPressMs) {
    runMotor(*selectedMotor, selectedMotor->nextForward);
    longPressHandled = true;
  }

  while (Serial.available() > 0) {
    const char command = static_cast<char>(Serial.read());
    switch (command) {
      case 'f': runMotor(motor1, true); break;
      case 'r': runMotor(motor1, false); break;
      case 's': stopMotor(motor1); break;
      case 'F': runMotor(motor2, true); break;
      case 'R': runMotor(motor2, false); break;
      case 'S': stopMotor(motor2); break;
      case 'a': case 'A': stopAll(); Serial.println("Both motors stopped."); break;
      case '+':
        motorSpeed = motorSpeed >= kMaxSpeed - kSpeedStep ? kMaxSpeed : motorSpeed + kSpeedStep;
        Serial.printf("PWM: %u/255\n", motorSpeed); updateDisplay(); break;
      case '-':
        motorSpeed = motorSpeed <= kMinSpeed + kSpeedStep ? kMinSpeed : motorSpeed - kSpeedStep;
        Serial.printf("PWM: %u/255\n", motorSpeed); updateDisplay(); break;
      case '?': printHelp(); break;
      case '\r': case '\n': case ' ': break;
      default: Serial.println("Unknown command. Send ? for help."); break;
    }
  }
}
