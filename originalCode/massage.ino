
////////////////////////////////////////////////////////////////////
void msg1()
{
    matrix.setTextSize(1);
    matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
    matrix.setTextColor(LED_ON);
    matrix.setRotation(1);
    for (int8_t x = 7; x >= -55; x--)
    { // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
        matrix.clear();
        matrix.setCursor(x, 0);    // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("sw1 press"); // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();
        delay(30);
    }
    matrix.setRotation(0);
}

////////////////////////////////////////////////////////////////////////////

void msg2()
{
    matrix.setTextSize(1);
    matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
    matrix.setTextColor(LED_ON);
    matrix.setRotation(1);
    for (int8_t x = 7; x >= -100; x--)
    { // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
        matrix.clear();
        matrix.setCursor(x, 0); // matrix.setCursor(x,0);  //ถ้ามี x ตัวหนังสือจะวิ่ง  // matrix.setCursor(0,0); ==> ไม่วิ่ง
        // matrix.print("Tee World");           // ข้อความที่ต้องการให้วิ่ง
        matrix.print("P1=" + String(port1) + " " + "P2=" + String(port2)); // ข้อความที่ต้องการให้วิ่ง
                                                                           // matrix.print(port1);
        matrix.writeDisplay();
        delay(25);
    }
    // matrix.setRotation(0);
}

void msg3()
{
    matrix.setTextSize(1);
    matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
    matrix.setTextColor(LED_ON);
    matrix.setRotation(1);
    for (int8_t x = 7; x >= -100; x--)
    { // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
        matrix.clear();
        matrix.setCursor(x, 0); // matrix.setCursor(x,0);  //ถ้ามี x ตัวหนังสือจะวิ่ง  // matrix.setCursor(0,0); ==> ไม่วิ่ง
        // matrix.print("Tee World");           // ข้อความที่ต้องการให้วิ่ง
        matrix.print("P3=" + String(port3) + " " + "P4=" + String(port4)); // ข้อความที่ต้องการให้วิ่ง
                                                                           // matrix.print(port1);
        matrix.writeDisplay();
        delay(25);
    }
    // matrix.setRotation(0);
}

void msg_count()
{

    for (int y = 1; y >= 0; y--)
    {                         // ให้วนรอบโดยกำหนดให้ X = 0 ถึง 9
        Serial.print("Y = "); // พิมพ์ข้อมความส่งเข้าคอมพิวเตอร์ "X = "
        Serial.println(y);    // พิมพ์ค่าชองตัวแปร x
        matrix.setTextSize(1);
        matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);
        for (int8_t x = 7; x >= -20; x--)
        { // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
            matrix.clear();
            matrix.setCursor(0, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง  matrix.setCursor(x,0); ==> วิ่ง
                                    //  matrix.print("sw1 press");           // ข้อความที่ต้องการให้วิ่ง
            matrix.print(y);        // ข้อความที่ต้องการให้วิ่ง
            matrix.writeDisplay();
            delay(30);
        }
        matrix.setRotation(0);

        delay(200); // หน่วงเวลา 990mS
    }
}

//////////////////////////////////////////////////////////////////////////

/*void  msg_sound_count_()  //
{

                for (int y = 8; y >=0  ; y--) { //ให้วนรอบโดยกำหนดให้ X = 0 ถึง 9
        Serial.print("Y = "); // พิมพ์ข้อมความส่งเข้าคอมพิวเตอร์ "X = "
        Serial.println(y); // พิมพ์ค่าชองตัวแปร x
                matrix.setTextSize(1);
                matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
                matrix.setTextColor(LED_ON);
                matrix.setRotation(1);
                for (int8_t x=7; x>=-20; x--) {   // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
                  matrix.clear();
                  matrix.setCursor(0,0);   // matrix.setCursor(0,0); ==> ไม่วิ่ง  matrix.setCursor(x,0); ==> วิ่ง
                //  matrix.print("sw1 press");           // ข้อความที่ต้องการให้วิ่ง
                   matrix.print(y);           // ข้อความที่ต้องการให้วิ่ง
                  matrix.writeDisplay();
                  delay(30);
                  }
                   matrix.setRotation(0);

           delay(200);
          if    (y==5) { sound_buzzer();  }
          else  if (y==3) {sound_buzzer();  }
          else  if (y==2) {sound_buzzer();  }
          else  if (y==1) {sound_buzzer();  }

          else  if (y==0) {  sound_buzzer(); }



        }  //end for

}

//////////////////////////////////////////////////////////////////////////////
 void  sound_buzzer()
 {
  //tone(BUZZER_PIN, NOTE_E4, 500, BUZZER_CHANNEL);
 // delay(10);
  //noTone(BUZZER_PIN, BUZZER_CHANNEL);
 // delay(5);
   tone(BUZZER_PIN, NOTE_C7 , 500, BUZZER_CHANNEL);
  delay(5);
  noTone(BUZZER_PIN, BUZZER_CHANNEL);
  delay(400);

 }*/

//////////////////////////////////////////////////////////////////////////////

////////////ข้อความเมนู//////////////////////////
void msg111()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0)
        {
            matrix.setRotation(0);
            return;
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("1readport"); // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

    //////////////////////////////OLD COMMAND//////////////////////////////
    /*                    matrix.setTextSize(1);
                  matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
                  matrix.setTextColor(LED_ON);
                  matrix.setRotation(1);
                  for (int8_t x=7; x>=-55; x--) {   // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
                      // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
                        if (sw1() == 0 || sw2() == 0) {
                            break;  // ออกจาก loop ถ้ามีการกดสวิตช์
                        }


                    matrix.clear();
                    matrix.setCursor(x,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
                    matrix.print("1readport");           // ข้อความที่ต้องการให้วิ่ง
                    matrix.writeDisplay();
                    delay(30);
                  }
                  matrix.setRotation(0);
    */

} // end void

////////////////////////////////////////////////////////////////////////////

void msg222()
{
    /// คำสั่งโปรแกรมเดิม
    /*          matrix.setTextSize(1);
        matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);
        for (int8_t x=7; x>=-55; x--) {   // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
            // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
              if (sw1() == 0 || sw2() == 0) {
                  break;  // ออกจาก loop ถ้ามีการกดสวิตช์
              }


          matrix.clear();
          matrix.setCursor(x,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
          matrix.print("2L-R-backstop");           // ข้อความที่ต้องการให้วิ่ง
          matrix.writeDisplay();
          delay(30);
        }
        matrix.setRotation(0);
  */
    /// คำสั่งโปรแกรมเดิม
    //////////////ทดสอบคำสั่งใหม่////////////////

    // ประกาศตัวแปรสำหรับจัดการเวลา
    /// unsigned long previousMillis = 0;  // เวลาที่ผ่านมาครั้งล่าสุด
    //  const long interval = 30;          // ระยะเวลาที่ต้องการ (เดิมใช้ delay 30)
    //  int8_t scrollPosition = 7;         // ตำแหน่งเริ่มต้นของข้อความ
    // bool isScrolling = true;  // เพิ่มตัวแปรควบคุมสถานะการเลื่อน

    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0)
        {
            matrix.setRotation(0);
            return;
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("2wang1");    // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7; // Reset position
        }

        needsUpdate = false;
    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg333()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("3LLB");      // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg444()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("4Pro4");     // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg555()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("5TR_com");   // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg666()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("Encoder Run");      // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg777()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("PID test");  // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg888()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("left turn");   // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg999()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("right turn");      // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg10()
{
    unsigned long currentMillis = millis();

    if (currentMillis - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = currentMillis;
        needsUpdate = true; // เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    }

    // Only update when needed   //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา
    if (needsUpdate)
    {
        // Check switches first
        if (sw1() == 0 || sw2() == 0) // ตรวจสอบสวิตช์ในแต่ละรอบของ loop
        {
            matrix.setRotation(0);
            return; // ออกจาก loop ถ้ามีการกดสวิตช์
        }

        // Setup matrix
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);

        // Clear and draw
        matrix.clear();
        matrix.setCursor(xPos, 0); // matrix.setCursor(0,0); ==> ไม่วิ่ง
        matrix.print("MainProg");    // ข้อความที่ต้องการให้วิ่ง
        matrix.writeDisplay();

        // Move position for next update
        xPos--;
        if (xPos <= -55)
        {
            xPos = 7;
        } // Reset position
        needsUpdate = false;

    } // end if

} // end void

////////////////////////////////////////////////////////////////

void msg_MENU()
{
    const unsigned long now = millis();
    if (needsUpdate || now - previousMillis >= SCROLL_DELAY)
    {
        previousMillis = now;
        needsUpdate = false;
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setRotation(1);
        matrix.clear();
        matrix.setCursor(xPos, 0);
        matrix.print("MENU");
        matrix.writeDisplay();
        if (--xPos < -24)
            xPos = 7;
    }
}

void readport_matrix()
{
    static int16_t sensorX = 0;
    const unsigned long now = millis();
    if (needsUpdate || now - previousMillis >= 80)
    {
        if (needsUpdate)
            sensorX = 0;
        needsUpdate = false;
        previousMillis = now;

        readport();
        char text[48];
        snprintf(text, sizeof(text), "P1=%d P2=%d P3=%d P4=%d", port1, port2, port3, port4);
        Serial.println(text);
        matrix.setRotation(1);
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.clear();
        matrix.setCursor(sensorX, 0);
        matrix.print(text);
        matrix.writeDisplay();
        if (--sensorX < -6 * (int)strlen(text))
            sensorX = 7;
    }
}
