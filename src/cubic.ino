#include <ESP32Servo.h>

Servo myServo;

bool beginCubeServo()
{
   myServo.setPeriodHertz(50);
   myServo.attach(Board::cubeServo, 1000, 2000);
   cubeReady = myServo.attached();
   return cubeReady;
}

bool writeCubeServo(int angle)
{
   if (!cubeReady || !myServo.attached())
      return false;

   myServo.write(constrain(angle, 0, 180));
   return true;
}

static void moveCubePusher(int angle, unsigned long waitMs)
{
   if (!writeCubeServo(angle))
   {
      abortMotion("Cube servo PWM failed");
      return;
   }

   waitDuringRoute(waitMs);
}

void wang1()
{
   const int homeAngle = 90;
   const int dropAngle = 270;
   const int pushAngle = 45;

   ao();
   moveCubePusher(homeAngle, 25);
   moveCubePusher(dropAngle,200);
   moveCubePusher(pushAngle, 150);
   moveCubePusher(homeAngle, 5);
}

void wang2()
{
   ao();
   moveCubePusher(15, 100);
   moveCubePusher(5, 300);
   moveCubePusher(15, 100);
}
