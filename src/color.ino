void black_Line(int action)
{ // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
    ao();
    resetEncoderPID();

    const unsigned long startedAt = millis();
    while (1)
    {
        checkLineSearchTime(startedAt);
        readport();

        if (port1 < ref1 && port2 < ref2)
        {
            // หยุดและออกจากลูป
            runfd(0, 0);
            runfd(-50, -50); // braking pulse
            holdDriveFor(50);           // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        if (encoderLapLimitReached())
            break;
        // Keep the encoder PID active while both front sensors are being sampled.
        runEncoderPID(50);
        yield();

    } // end  while

    ao();
    if (action == 1)
    {
        // ไปข้างหน้า
        run_encoder2(100);
    }
    else if (action == 2)
    {
        // ถอยหลัง
        goback_encoder(100);
    }
    else if (action == 3)
    {
        // lEFT
        RR_encoder();
    }
    else if (action == 4)
    {
        // RIGHT
        LL_encoder();
    }
    // หยุดการทำงานหลังจากออกจากลูป

    delay(100); // รอเวลาเพื่อรับคำสั่งถัดไป
    wang1();
    ao();

} // end linestop

////////////////////////////////////////////////

////////////////////////////////////////////////
void color_green()
{ // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
    ao();
    resetEncoderPID();
    linestop();

    ao();
    //goback_encoder(143);

    // หยุดการทำงานหลังจากออกจากลูป

    delay(100); // รอเวลาเพื่อรับคำสั่งถัดไป
    wang1();
    ao();

} // end linestop

/////////////////////////////////////////////////////////////////////////////////////////////////

void color_red()
{ // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
    ao();
    resetEncoderPID();
    const unsigned long startedAt = millis();
    while (1)
    {
        checkLineSearchTime(startedAt);
        readport(); // อ่านค่าจากพอร์ต (assumed function)

        if (port1 < ref1 && port2 < ref2)
        {
            // หยุดและออกจากลูป
            runfd(0, 0);
            runfd(-50, -40); // หยุดลุย    runfd(-60,-51);
            holdDriveFor(50);           // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        if (encoderLapLimitReached())
            break;
        runEncoderPID(60);

    } // end  while

    ao();
    goback_encoder(143); // ถอย หมุนครึ่งรอบล้อ

    // หยุดการทำงานหลังจากออกจากลูป

    delay(100); // รอเวลาเพื่อรับคำสั่งถัดไป
    wang1();
    ao();

} // end linestop

void color_yellow()
{ // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า

    ao();
    resetEncoderPID();
    const unsigned long startedAt = millis();
    while (1)
    {
        checkLineSearchTime(startedAt);
        readport(); // อ่านค่าจากพอร์ต (assumed function)

        if (port1 < ref1 && port2 < ref2)
        {
            // หยุดและออกจากลูป
            runfd(0, 0);
            runfd(-50, -40); // หยุดลุย    runfd(-60,-51);
            holdDriveFor(50);           // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        if (encoderLapLimitReached())
            break;
        runEncoderPID(60);

    } // end  while

    ao();
    goback_encoder(143); // ถอย หมุนครึ่งรอบล้อ

    // หยุดการทำงานหลังจากออกจากลูป

    delay(100); // รอเวลาเพื่อรับคำสั่งถัดไป
    wang1();
    ao();

} // end linestop

void color_blue()
{ // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
    ao();
    resetEncoderPID();

    const unsigned long startedAt = millis();
    while (1)
    {
        checkLineSearchTime(startedAt);
        readport(); // อ่านค่าจากพอร์ต (assumed function)

        if (port1 < ref1 && port2 < ref2)
        {
            // หยุดและออกจากลูป
            ao();
            runfd(0, 0);
            runfd(-50, -50); // braking pulse
            holdDriveFor(30);           // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        if (encoderLapLimitReached())
            break;
        runEncoderPID(60);

    } // end  while

    ao();

    goback_encoder(143); // ถอย หมุนครึ่งรอบล้อ

    // หยุดการทำงานหลังจากออกจากลูป

    // delay(100);     // รอเวลาเพื่อรับคำสั่งถัดไป
    wang1();
    ao();

} // end linestop
