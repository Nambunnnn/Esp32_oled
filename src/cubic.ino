bool beginCubeServo()
{
  if (Board::cubeServoEnabled) SV1.attach(Board::cubeServo, 1000, 2000);
  return SV1.attached();
}

static void moveCubePusher(int angle, unsigned long waitMs)
{
  if (Board::cubeServoEnabled) {
    requireCubeServo();
    SV1.write(constrain(angle, 0, 180));
    delay(waitMs);
  }
}

void wang1()
{
   const int homeAngle = 90;
   const int dropAngle = 200;
   const int pushAngle = 45;

   ao();
   moveCubePusher(homeAngle, 100);
   moveCubePusher(dropAngle, 250);
   moveCubePusher(pushAngle, 100);
   moveCubePusher(homeAngle, 150);
}

void wang2()
{
   ao();
   moveCubePusher(15, 100);
   moveCubePusher(5, 300);
   moveCubePusher(15, 100);
}
