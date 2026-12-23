bool beginCubeServo()
{
  if (Board::cubeServoEnabled) SV1.attach(Board::cubeServo, 1000, 2000);
  return SV1.attached();
}

static void moveCubePusher(int angle, unsigned long waitMs)
{
<<<<<<< HEAD
   if (!writeCubeServo(angle))
   {
      abortMotion("Cube servo PWM failed");
      return;
   }

   waitDuringRoute(waitMs);
=======
  if (Board::cubeServoEnabled) {
    requireCubeServo();
    SV1.write(constrain(angle, 0, 180));
    delay(waitMs);
  }
>>>>>>> transfer
}

void wang1()
{
   const int homeAngle = 90;
   const int dropAngle = 200;
   const int pushAngle = 45;

   ao();
<<<<<<< HEAD
   moveCubePusher(homeAngle, 25);
   moveCubePusher(dropAngle,200);
   moveCubePusher(pushAngle, 150);
=======
   moveCubePusher(homeAngle, 10);
   moveCubePusher(dropAngle, 250);
   moveCubePusher(pushAngle, 100);
>>>>>>> transfer
   moveCubePusher(homeAngle, 5);
}

void wang2()
{
   ao();
   moveCubePusher(15, 100);
   moveCubePusher(5, 300);
   moveCubePusher(15, 100);
}
