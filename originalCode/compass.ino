static float gyroBias = 0.0f;
static float compassYaw = 0.0f;
static float compassRate = 0.0f;
static unsigned long lastCompassSample = 0;
static bool compassHasSample = false;
static const unsigned long COMPASS_SAMPLE_LIMIT_US = 60000UL;

static bool readGyroZ(float &rate)
{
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

bool updateCompass()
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

void runcompass(int wheel_pulse) //  Ok  good วิ่งตรงโดยใช้เข็มทิศ กำหนดหยุดโดยวัดการหมุนนของล้อ *แต่ไม่หยุด
{
  // mpu6050.update();
  updateCompass();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  // yawAngle1 = mpu6050.getAngleZ();   // old
  yawAngle1 = getCompassYaw();
  // yawAngle = yawAngle - yawAngle;
  yawAngle2 = 0;        // yawAngle = mpu6050.getAngleZ();
  direct_degree = 1000; // set direct_degree เป็นค่าเริ่มต้น  1000

  while (1)
  {
    // mpu6050.update();
    updateCompass();
    readport();
    yawAngle2 = getCompassYaw();
    direct_degree = 1000 + (yawAngle2 - yawAngle1);

    Serial.println("Z Angle: " + String(yawAngle1) + "  " + "Direct Angle: " + String(direct_degree) + " " + "pulse = " + String(left_wheel_pulse_count));
    // Serial.println(left_wheel_pulse_count);
    if ((direct_degree >= 999) && (direct_degree <= 1001))
    {
      runfd(50, 51);
    }
    // else if( direct_degree <= 1002  ) {runfd(50, 51);  }
    else if (direct_degree > 1001)
    {
      runfd(50, 0);
    } // runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเบนซ้าย
    else if (direct_degree < 999)
    {
      runfd(0, 50);
    } // runfd(50, 65); //direct_degree มากกว่า 1000  หุ่นเบนขวา

    else if (left_wheel_pulse_count || right_wheel_pulse_count > wheel_pulse)
    {
      ao();
      ao();
      break;
    }

    /*
    else if (port1 < ref1 && port2 < ref2)  {
          // หยุดและออกจากลูป
          runfd(0, 0);
          ikb.motor(1, 2, 50); ikb.motor(2, 2, 50);   // braking pulse
          delay(50);      // รอเวลาเพื่อรับคำสั่งถัดไป
          break;
      }
      */

    // else if (left_wheel_pulse_count || right_wheel_pulse_count > wheel_pulse)  { ao(); ao();  break;}

  } // end while

  ao();

} // end void

/////////////////////////////////////////////////////////////////////////////////

void testcompass() //  ทดสอบการทำงานของเข็มทิศ หมุนขวาค่าลด  หมุนซ้าย ค่าเพิ่ม
{
  updateCompass();
  ao();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  // yawAngle1 = mpu6050.getAngleZ();   // old
  yawAngle1 = getCompassYaw();
  // yawAngle = yawAngle - yawAngle;
  yawAngle2 = 0;       // yawAngle = mpu6050.getAngleZ();
  direct_degree = 500; // set direct_degree เป็นค่าเริ่มต้น  1000

  while (0.5)
  {
    updateCompass();
    readport();
    yawAngle2 = getCompassYaw();
    direct_degree = 500 + (yawAngle2 - yawAngle1);

    Serial.println("Z Angle: " + String(yawAngle1) + "  " + "Direct Angle: " + String(direct_degree) + " " + "pulse = " + String(left_wheel_pulse_count));
    matrix.setTextSize(1);
    matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
    matrix.setTextColor(LED_ON);
    matrix.setRotation(1);

    if (sw1() == 0 || sw2() == 0)

    {
      break;
    } // ออกจาก loop ถ้ามีการกดสวิตช์

    // Serial.println(direct_degree);
    //  Serial.println("Z Angle: " +String(direct_degree));
    matrix.clear();
    matrix.setCursor(0, 0);      // matrix.setCursor(0,0); ==> ไม่วิ่ง
    matrix.print(direct_degree); // ข้อความที่ต้องการให้แสดง
    matrix.writeDisplay();

  } // end while
  matrix.setRotation(0);

} // end void

///////////////////////////////////////////////////////////////////////////////////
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

  updateCompass();
  float yawAngle1 = getCompassYaw(); // เก็บค่ามุมก่อนหมุน
  float targetAngle = turn_degree;

  // ฟังก์ชันคำนวณความต่างของมุม
  auto getDeltaAngle = [&]()
  {
    updateCompass();
    float currentAngle = getCompassYaw(); // อัพเดทค่ามุมปัจจุบัน
    return BASE_ANGLE + (currentAngle - yawAngle1);
  };

  // Phase 1: การเลี้ยวหยาบ
  while (true)
  {
    float currentDelta = getDeltaAngle();

    matrix.clear();
    matrix.setRotation(1);
    matrix.setTextSize(1);
    matrix.setTextWrap(false);
    matrix.setTextColor(LED_ON);
    matrix.setCursor(0, 0);
    matrix.print(currentDelta);
    matrix.writeDisplay();

    if (currentDelta > (targetAngle + COARSE_TOLERANCE))
    {
      ikb.motor(1, 1, INITIAL_SPEED);
      ikb.motor(2, 2, INITIAL_SPEED);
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

  matrix.setRotation(0);
  while (stabilityCounter < STABILITY_THRESHOLD)
  {
    float currentDelta = getDeltaAngle();

    if (currentDelta > (targetAngle + FINE_TOLERANCE))
    {
      ikb.motor(1, 1, FINE_TUNE_SPEED);
      ikb.motor(2, 2, FINE_TUNE_SPEED);
      stabilityCounter = 0;
    }
    else if (currentDelta < (targetAngle - FINE_TOLERANCE))
    {
      ikb.motor(1, 2, FINE_TUNE_SPEED);
      ikb.motor(2, 1, FINE_TUNE_SPEED);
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

  /*
     /////////////////////OLD CODE โค้ดเดิม/////////////////////
     ao();
      mpu6050.update();
     left_wheel_pulse_count = 0;
     right_wheel_pulse_count = 0;

    yawAngle1 = mpu6050.getAngleZ();
    //yawAngle = yawAngle - yawAngle;
    yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ();
    direct_degree = 500;  //set direct_degree เป็นค่าเริ่มต้น  1000



      while(1)
      {
       mpu6050.update();
       readport();
       yawAngle2 = mpu6050.getAngleZ();
       direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม


          // Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );
           matrix.setTextSize(1);
           matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
           matrix.setTextColor(LED_ON);
           matrix.setRotation(1);

            //if (sw1() == 0 || sw2() == 0)  { break;  }  // ออกจาก loop ถ้ามีการกดสวิตช์   //  if (sw1() == 0 || sw2() == 0)
            if ( direct_degree > (turn_degree + 6) )  {  ikb.motor(1, 1, 50);  ikb.motor(2, 2, 50);    }
            else if ( direct_degree <= (turn_degree + 6) )  {  ao(); break;  }      //410,   391

                  //Serial.println(direct_degree);
                //  Serial.println("Z Angle: " +String(direct_degree));
     matrix.clear();
     matrix.setCursor(0,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
     matrix.print(direct_degree);           // ข้อความที่ต้องการให้วิ่ง
     matrix.writeDisplay();

      }  //end while

       ao();
        matrix.setRotation(0);

         while(1)    // while 2 //
      {
       mpu6050.update();
       yawAngle2 = mpu6050.getAngleZ();
       direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
       readport();

             if ( direct_degree > (turn_degree + 1) )  {  ikb.motor(1, 1, 45);  ikb.motor(2, 2, 45);    }
             else if ( direct_degree < (turn_degree - 1))  {  ikb.motor(1, 2, 45);  ikb.motor(2, 1, 45);    }
             else if ( direct_degree == turn_degree )  {  ao(); break;  }

      }  //end while 2

     ao();

     */
} // end void

///////////////////////////////////////////////////////////////////////////////////

void turn_LL_compass(int turn_degree) //  เลี้ยว ซ้าย โดยใช้เข็มทิศ
{
  ao();

  const int INITIAL_SPEED = 50;       // 50  95
  const int FINE_TUNE_SPEED = 35;     // 35  50
  const float COARSE_TOLERANCE = 4.0; // const float COARSE_TOLERANCE = 5.0; มุมเผื่อค่าผิดพลาดอย่างหยาบ
  const float FINE_TOLERANCE = 1.0;
  const int BASE_ANGLE = 500;

  ao();       // หยุดมอเตอร์ก่อนเริ่มการเลี้ยว
  delay(100); // รอให้หุ่นยนต์หยุดนิ่งสนิท

  updateCompass();
  float yawAngle1 = getCompassYaw(); // เก็บค่ามุมก่อนหมุน
  float targetAngle = turn_degree;

  // ฟังก์ชันคำนวณความต่างของมุม
  auto getDeltaAngle = [&]()
  {
    updateCompass();
    float currentAngle = getCompassYaw(); // อัพเดทค่ามุมปัจจุบัน
    return BASE_ANGLE + (currentAngle - yawAngle1);
  };

  // Phase 1: การเลี้ยวหยาบ
  while (true)
  {
    float currentDelta = getDeltaAngle();

    matrix.clear();
    matrix.setRotation(1);
    matrix.setTextSize(1);
    matrix.setTextWrap(false);
    matrix.setTextColor(LED_ON);
    matrix.setCursor(0, 0);
    matrix.print(currentDelta);
    matrix.writeDisplay();

    if (currentDelta < (targetAngle - COARSE_TOLERANCE))
    {                      // if(currentDelta > (targetAngle + COARSE_TOLERANCE)) {
      ikb.motor(1, 2, 50); //  ikb.motor(1, 1, INITIAL_SPEED);
      ikb.motor(2, 1, 50); //  ikb.motor(2, 2, INITIAL_SPEED);
    }
    else
    {
      ao();
      break;
    }

    readport(); // อ่านค่าพอร์ตต่างๆ
  }

  delay(100); // รอให้หุ่นยนต์หยุดนิ่ง

  /*
  // Phase 2: การปรับละเอียด
  int stabilityCounter = 0;
  const int STABILITY_THRESHOLD = 10;

  matrix.setRotation(0);
  while(stabilityCounter < STABILITY_THRESHOLD) {
      float currentDelta = getDeltaAngle();

      if(currentDelta > (targetAngle + FINE_TOLERANCE)) {
          ikb.motor(1, 1, FINE_TUNE_SPEED);
          ikb.motor(2, 2, FINE_TUNE_SPEED);
          stabilityCounter = 0;
      }
      else if(currentDelta < (targetAngle - FINE_TOLERANCE)) {
          ikb.motor(1, 2, FINE_TUNE_SPEED);
          ikb.motor(2, 1, FINE_TUNE_SPEED);
          stabilityCounter = 0;
      }
      else {
          stabilityCounter++;
          ao();
      }

      readport();
  }

  ao(); // หยุดมอเตอร์เมื่อเสร็จสิ้น
  */
  ///////////////////////////////////OLD program  โปรแกรมเดิม  ///////////////////////////////////////////
  /*
     mpu6050.update();
    left_wheel_pulse_count = 0;
    right_wheel_pulse_count = 0;

   yawAngle1 = mpu6050.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ();
   direct_degree = 500;  //set direct_degree เป็นค่าเริ่มต้น  1000



     while(1)
     {
      mpu6050.update();
      readport();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม


         // Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );
          matrix.setTextSize(1);
          matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
          matrix.setTextColor(LED_ON);
          matrix.setRotation(1);

           //if (sw1() == 0 || sw2() == 0)  { break;  }  // ออกจาก loop ถ้ามีการกดสวิตช์   //  if (sw1() == 0 || sw2() == 0)
           if ( direct_degree > (turn_degree - 6) )  {  ikb.motor(1, 2, 50);  ikb.motor(2, 1, 50);    }
           else if ( direct_degree <= (turn_degree - 6) )  {  ao(); break;  }      //410,   391

                 //Serial.println(direct_degree);
               //  Serial.println("Z Angle: " +String(direct_degree));
    matrix.clear();
    matrix.setCursor(0,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
    matrix.print(direct_degree);           // ข้อความที่ต้องการให้วิ่ง
    matrix.writeDisplay();

     }  //end while

      ao();
       matrix.setRotation(0);

        while(1)    // while 2 //
     {
      mpu6050.update();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
      readport();

            if ( direct_degree > (turn_degree + 1) )  {  ikb.motor(1, 1, 45);  ikb.motor(2, 2, 45);    }
            else if ( direct_degree < (turn_degree - 1))  {  ikb.motor(1, 2, 45);  ikb.motor(2, 1, 45);    }
            else if ( direct_degree == turn_degree )  {  ao(); break;  }

     }  //end while 2

     */

  ao();

} // end void

///////////////////////////////////////////////////////////////////////////////////
