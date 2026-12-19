
static bool moveCubePusher(int angle, unsigned long waitMs)
{
   for (int attempt = 0; attempt < 3; ++attempt)
   {
      if (ikb.servo(1, angle))
      {
         delay(waitMs);
         return true;
      }
      delay(10);
   }
   Serial.println("Cube pusher command failed");
   return false;
}

void wang1() // วางขวา
{
   const int homeAngle = 10;
   const int pushAngle = 180;
   const int releaseAngle = 110;

   ao(); // Stop the drive motors before loading the servo.
   if (moveCubePusher(homeAngle, 300) &&
       moveCubePusher(pushAngle, 650) &&
       moveCubePusher(releaseAngle, 150))
   {
      // Ease off near the end of the stroke, then press again to free the cube.
      moveCubePusher(pushAngle, 600);
   }
   moveCubePusher(homeAngle, 350);
}

////////////////////////////////////////////////////////////

void wang2() // วางซ้าย
{
   ikb.servo(1, 15);
   delay(100); // port 1,  10 degree
   ikb.servo(1, 5);
   delay(300); // port 1,  60 degree
   ikb.servo(1, 15);
   delay(100);
}

/////////////////////////////////////////////////////////////////////////////////

void comback_start() /// กลับมารับลูกบากศก์ที่จุดเริ่มต้น  start  แล้วถอยหลังกลับเพื่อทำภาระกิจต่อ
{

   while (1)
   {
      readport(); // อ่านค่าจากพอร์ต (assumed function)

      // ตรวจสอบเงื่อนไขที่
      if ((port1 >= 800) && (port2 >= 800))
      {
         runfd(45, 46); // วิ่งตรง
      }
      else if ((port1 < 800) && (port2 < 800)) // เจอพื้นที่สีแดงให้หยุด
      {
         // หยุดและออกจากลูป
         ikb.motor(1, 2, 0);
         ikb.motor(2, 2, 0);
         ikb.motor(1, 2, 50);
         ikb.motor(2, 2, 50); // หยุดลุย    runfd(-60,-51);
         delay(50);           // รอเวลาเพื่อรับคำสั่งถัดไป
         break;
      }
   } /// end while

   run_encoder(150); // เดินพื้นที่สีแดงพื้นที่สีแดง
   // msg_sound_count_();  ///รอเวลา  8 วินาที  เพื่อเติมลูกบาศก์ ชุดใหม่เข้าไป
   goback_encoder(180); // ถอยหลัง
   LL_encoder();
   black_stop();
   run_encoder(50);

   LL_encoder();
}
