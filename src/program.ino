void Line_R_backstop() // เลี้ยขวา  90 องศา ใช้เอนโค้ดเดอร์และเข็มทิศ
{
  linestop();
  // RR_encoder();
  turncompass_RR(67); // 65
  black_stop();
  ao();
}

void Line_L_backstop() // เลี้ยขวา  90 องศา ใช้เอนโค้ดเดอร์และเข็มทิศ
{
  linestop();
  // LL_encoder();
  turncompass_LL(70); // เลี้ยวซ้ายโดยใช้เข็มทิศ
  black_stop();
  ao();
}

///////////////////////////////////////////////////////
void program4() // เลี้ยขวา  90 องศา ใช้เอนโค้ดเดอร์และเข็มทิศ   ***No Work
{
  ao();
  ao();
  /*run_encoder(650);  //2 หมา 550  ,650 พอดี
   linestop();
   turn_RR_compass(330); // เลี้ยวขวา
   black_stop();
   run_encoder(630); //ตรง
   //linestop();
     //ao();
      */

  /// sensor สี

  ///////////////

  // TEST ////
  /*

   black_stop();  ao();

   run_encoder_ranad(45,770);   //ข้ามลูกระนาด run_encoder_ranad(speed,encoder);  //ข้ามลูกระนาด
   ao();

  */

  /*
   runfd(50,51);

   holdDriveFor(2000);

  */

  //////////////////// ระยะของ encoder /////////////////////////////

  // run_encoder2(200); = 1เเผ่นครึ่ง

  // run_encoder2(250); = 2เเผ่น

  // run_encoder2(500); = 2ครึ่งเเผ่น

  // run_encoder2(550); = 3เเผ่น

  // run_encoder2(800); = 3ครึ่งเเผ่น

  // run_encoder2(850); = 4เเผ่น

  ////// program ///////

  run_blue();

  run_green();

  run_red();

  run_yellow();

  comeback();
}

////////////////////////////////////////////////////////////
void program5()
{
  // ao();

  // run_encoder_ranad(60,800);
  // linestop();
  // color_blue();
  // show_left_wheel_count();
  show_right_wheel_count();


  // ao();
}

///////////////////////////////////////////////////////////

void run_green() // วิ่งไปสีเขียว
{
  ao();
  goback_encoder(150);
  turncompass_RR(67);
  black_stop();
  ao();
  linestop();
  delay(1000);
  black_stop();
  ao();
  run_encoder2(250);
  ao();
  turncompass_RR(67);
  run_encoder2(240);
  turncompass_LL(67);
  black_stop();
  ao();
  run_encoder3(60, 200);
  turncompass_LL(67);
  run_encoder2(250);
  turncompass_RR(67);
  black_stop();
  ao();
  run_encoder_ranad(40, 770);
  run_encoder3(60, 300);
  turncompass_RR(67);
  run_encoder2(250);
  turncompass_RR(67);
  black_stop();
  ao();
  run_encoder3(60, 100);
  turncompass_LL(67);
  black_stop();
  ao();
  color_green();
}
////////////////////////////////////////////////////////////

void run_red() // วิ่งไปสีแดง
{

  /*run_encoder2(600);
   ao();
   RR_encoder();
   ao();
 */

  black_stop();
  run_encoder2(20);
  turncompass_LL(70);
  black_stop();
  run_encoder3(50, 200);
  turncompass_RR(70);
  run_encoder3(50, 200);
  turncompass_LL(70);
  black_stop();
  run_encoder3(50, 100);
  turncompass_LL(70);
  black_stop();
  black_stop();
  ao();
  run_encoder3(50, 600);
  delay(2000);
  black_stop();
  run_encoder2(20);
  turncompass_LL(70);
  black_stop();
  run_encoder3(50, 150);
  turncompass_RR(70);
  black_stop();
  run_encoder2(550);
  turncompass_LL(70);
  black_stop();
  run_encoder_ranad(40, 770);
  run_encoder3(60, 400);
  turncompass_RR(70);
  color_red();
}

//============================================================

void run_yellow() // วิ่งไปสีเหลือง
{
  /*
   run_encoder2(600);
   ao();
   RR_encoder();
   ao();
  */

  black_stop();
  run_encoder2(20);
  turncompass_RR(70);
  black_stop();
  linestop();
  delay(2000);
  black_stop();
  run_encoder2(20);
  turncompass_LL(70);
  black_stop();
  run_encoder2(250);
  turncompass_LL(70);
  black_stop();
  run_encoder3(60, 150);
  turncompass_LL(70);
  run_encoder3(60, 100);
  turncompass_LL(70);
  black_stop();
  color_yellow();
}

//============================================================

void run_blue() // วิ่งไปสีน้ำเงิน
{
  /*
   run_encoder2(600);
   ao();
   RR_encoder();
   ao();
  */
  run_encoder3(50, 400);
  turncompass_RR(65);
  black_stop();
  ao();
  run_encoder2(250);
  delay(2000);
  run_encoder3(50, 100);
  turncompass_RR(70);
  black_stop();
  ao();
  run_encoder2(250);
  turncompass_RR(70);
  black_stop();
  ao();
  run_encoder2(500);
  run_encoder_ranad(40, 770);
  run_encoder3(60, 50);
  turncompass_LL(70);
  run_encoder2(250);
  turncompass_RR(70);
  black_stop();
  ao();
  run_encoder3(50, 200);
  turncompass_RR(70);
  black_stop();
  ao();
  color_blue();
}
///===========================================================

void sybau()
{
  requireFrontSensors();
  readport();

  if (port1 >= ref1 && port2 >= ref1)
  {
    Serial.println("No black line");
  }
  else if (port1 < ref1 && port2 < ref1)
  {
    Serial.println("Black line detected");
  }
  delay(100); // Small delay to make output readable
}

////////////////////////////////////////////////////////////////

void comeback() // after color_yellow
{
  black_stop();
  run_encoder2(20);
  turncompass_LL(70);
  black_stop();
  run_encoder2(250);
  turncompass_RR(70);
  black_stop();
  run_encoder3(60, 200);
  turncompass_LL(70);
  run_encoder2(250);
  turncompass_RR(70);
  black_stop();
  run_encoder_ranad(40, 770);
  turncompass_RR(70);
  linestop();
}

void runForwardPIDForEncoderCounts(int speed, long targetEncoderCounts)
{
  if (targetEncoderCounts <= 0 || speed <= 0)
  {
    //ao();
    return;
  }

  //ao();
  resetWheelEncoderCounts();
  resetEncoderPID();

  long leftCount = 0;
  long rightCount = 0;
  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);

    const long averageEncoderCount = (leftCount + rightCount) / 2;
    const long countsRemaining = targetEncoderCounts - averageEncoderCount;
    if (encoderDistanceReached(countsRemaining, targetEncoderCounts))
      break;

    const int approachSpeed = encoderApproachSpeed(speed, countsRemaining, targetEncoderCounts);
    runEncoderPID(approachSpeed);
    delay(1);
  }

  stopEncoderDrive();
}

void Go_Tilted(int speed, unsigned long durationMs)
{
  if (speed == 0 || durationMs == 0)
  {
    ao();
    return;
  }

  const int driveSpeed = constrain(speed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  const unsigned long startTime = millis();
  resetEncoderPID();
  while ((unsigned long)(millis() - startTime) < durationMs) {
    runHeadingPID(driveSpeed);
    delay(1);
  }

  ao();
}

void left_turn(){
  turnEncoderLeft(90);
}
void right_turn(){
  turnEncoderRight(90);
  //turncompass_RR(90);
  //ao();
  //delay(300);
}
void encoderRun(){
  //runForwardPIDForEncoderCounts(50, ENCODER_COUNTS_PER_WHEEL_LAP * 4);
  black_stop();
}

// Main functions For Run
int BASE_SPEED = 100;
int SLOW_SPEED = 60;

void Go_Green(){
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 4);
  right_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED,ENCODER_COUNTS_PER_WHEEL_LAP * 3 - 85);
  right_turn();
  linestop();
  right_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED,ENCODER_COUNTS_PER_WHEEL_LAP);
  left_turn();
  color_green();
  goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP - 150);
}
void Go_Checkpoint_1(){
  left_turn();
  //goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP - 285);
  //black_stop();
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 2.5);
  right_turn();
  linestop();
  right_turn();
  linestop();
  goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP + 125);
  right_turn();
}
void Go_Checkpoint_2(){
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 4);
  right_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 3 - 225);
  right_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP);
  left_turn();
  goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP - 185);
  runForwardPIDForEncoderCounts(SLOW_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 4 - 125);
}
void Go_Green_2(){
  right_turn();
  color_green();
  goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP - 286);
  right_turn();
  right_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED,ENCODER_COUNTS_PER_WHEEL_LAP);
  color_green();
  goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP);
  left_turn();
}
void Go_Green_3(){
  runForwardPIDForEncoderCounts(SLOW_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 4 - 125);
  left_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 2);
  right_turn();
  color_green();
  goback_encoder(ENCODER_COUNTS_PER_WHEEL_LAP);
  right_turn();

}
void Go_Back(){
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 1 - 125);
  left_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED, ENCODER_COUNTS_PER_WHEEL_LAP * 4 + 125);
  right_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED,ENCODER_COUNTS_PER_WHEEL_LAP * 3);
  left_turn();
  linestop();
  left_turn();
  runForwardPIDForEncoderCounts(BASE_SPEED,ENCODER_COUNTS_PER_WHEEL_LAP * 4);
}
void normal_motor(){
  runfd(60,60);
  holdDriveFor(2000);
  ao();
}
void mainProgram()
{
  // The menu already displays the active program.
  if (!sampleCompass())
    abortMotion("Gyro read failed before route");
  routeTargetYaw = getCompassYaw();
  // One wheel lap is 286 encoder counts: runForwardPIDForEncoderCounts(25, ENCODER_COUNTS_PER_WHEEL_LAP);
  //Go_Green();
  //normal_motor();
  Go_Green();
  Go_Checkpoint_1();
  Go_Checkpoint_2();
  Go_Green_2();
  Go_Green_3();
  Go_Back();
  routeTargetYaw = NAN;
}
