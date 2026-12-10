void runfd(int motor1, int motor2);

struct EncoderBalanceState
{
  float currentBaseSpeed;
  float currentCorrection;
  unsigned long previousTimeUs;
  long previousLeftCount;
  long previousRightCount;
  float integralCorrection;
  float headingErrorCounts;
  float previousHeadingError;
  float filteredHeadingRate;
  int lastDirection;
  bool encoderBaselineInitialized;
};

static EncoderBalanceState encoderBalance = {0.0f, 0.0f, 0, 0, 0, 0.0f, 0.0f, 0.0f, 0.0f, 0, false};

void resetDrivePID()
{
  encoderBalance.currentBaseSpeed = 0.0f;
  encoderBalance.currentCorrection = 0.0f;
  encoderBalance.integralCorrection = 0.0f;
  encoderBalance.headingErrorCounts = 0.0f;
  encoderBalance.previousHeadingError = 0.0f;
  encoderBalance.filteredHeadingRate = 0.0f;
  encoderBalance.lastDirection = 0;
  encoderBalance.previousTimeUs = micros();
  encoderBalance.encoderBaselineInitialized = false;
}

void runEncoderBalancePID(int baseSpeed)
{
  const float KP_PWM_PER_COUNT = 2.0f;
  const float KI_PWM_PER_COUNT_SECOND = 0.5f;
  const float KD_PWM_PER_COUNT_PER_SECOND = 0.0f;
  const float RATE_FILTER = 0.35f;
  const float MIN_CORRECTION = 6.0f;
  const float MAX_CORRECTION = 30.0f;
  const float CORRECTION_SPEED_RATIO = 0.35f;
  const float MAX_MOTOR_SPEED = 100.0f;
  const float ACCEL_LIMIT = 250.0f;
  const float DECEL_LIMIT = 400.0f;
  const unsigned long LOOP_US = 10000UL;

  const unsigned long nowUs = micros();
  if (nowUs - encoderBalance.previousTimeUs < LOOP_US)
    return;

  float dt = (nowUs - encoderBalance.previousTimeUs) / 1000000.0f;
  encoderBalance.previousTimeUs = nowUs;
  dt = constrain(dt, 0.002f, 0.05f);

  const float requestedSpeed = constrain((float)baseSpeed, -MAX_MOTOR_SPEED, MAX_MOTOR_SPEED);
  const bool speedingUp = fabsf(requestedSpeed) > fabsf(encoderBalance.currentBaseSpeed) &&
                          requestedSpeed * encoderBalance.currentBaseSpeed >= 0.0f;
  const float maxSpeedChange = (speedingUp ? ACCEL_LIMIT : DECEL_LIMIT) * dt;
  encoderBalance.currentBaseSpeed += constrain(requestedSpeed - encoderBalance.currentBaseSpeed, -maxSpeedChange, maxSpeedChange);

  int direction = 0;
  if (encoderBalance.currentBaseSpeed > 0.5f)
    direction = 1;
  else if (encoderBalance.currentBaseSpeed < -0.5f)
    direction = -1;

  if (direction != 0 && encoderBalance.lastDirection != 0 && direction != encoderBalance.lastDirection)
  {
    encoderBalance.headingErrorCounts = 0.0f;
    encoderBalance.previousHeadingError = 0.0f;
    encoderBalance.filteredHeadingRate = 0.0f;
    encoderBalance.integralCorrection = 0.0f;
  }
  if (direction != 0)
    encoderBalance.lastDirection = direction;

  long leftCount;
  long rightCount;
  noInterrupts();
  leftCount = left_wheel_pulse_count;
  rightCount = right_wheel_pulse_count;
  interrupts();

  if (!encoderBalance.encoderBaselineInitialized)
  {
    encoderBalance.previousLeftCount = leftCount;
    encoderBalance.previousRightCount = rightCount;
    encoderBalance.encoderBaselineInitialized = true;
  }

  const long leftDelta = leftCount - encoderBalance.previousLeftCount;
  const long rightDelta = rightCount - encoderBalance.previousRightCount;
  encoderBalance.previousLeftCount = leftCount;
  encoderBalance.previousRightCount = rightCount;

  encoderBalance.headingErrorCounts += (float)(rightDelta - leftDelta) * (float)encoderBalance.lastDirection;

  const float headingError = encoderBalance.headingErrorCounts;
  const float headingRate = (headingError - encoderBalance.previousHeadingError) / dt;
  encoderBalance.previousHeadingError = headingError;
  encoderBalance.filteredHeadingRate += RATE_FILTER * (headingRate - encoderBalance.filteredHeadingRate);

  const float correctionLimit = constrain(fabsf(encoderBalance.currentBaseSpeed) * CORRECTION_SPEED_RATIO, MIN_CORRECTION, MAX_CORRECTION);
  const float proportionalCorrection = KP_PWM_PER_COUNT * headingError;
  const float derivativeCorrection = KD_PWM_PER_COUNT_PER_SECOND * encoderBalance.filteredHeadingRate;

  if (direction != 0)
  {
    const float proposedIntegral = constrain(
        encoderBalance.integralCorrection + KI_PWM_PER_COUNT_SECOND * headingError * dt,
        -0.6f * correctionLimit, 0.6f * correctionLimit);
    const float unsaturatedCorrection = proportionalCorrection + proposedIntegral + derivativeCorrection;
    if (fabsf(unsaturatedCorrection) < correctionLimit ||
        unsaturatedCorrection * headingError < 0.0f)
    {
      encoderBalance.integralCorrection = proposedIntegral;
    }
  }

  encoderBalance.currentCorrection = constrain(
      proportionalCorrection + encoderBalance.integralCorrection + derivativeCorrection,
      -correctionLimit, correctionLimit);

  if (direction == 0)
  {
    runfd(0, 0);
    return;
  }

  float rightOutput = encoderBalance.currentBaseSpeed - encoderBalance.currentCorrection;
  float leftOutput = encoderBalance.currentBaseSpeed + encoderBalance.currentCorrection;

  const float overflow = fmaxf(fabsf(rightOutput), fabsf(leftOutput)) - MAX_MOTOR_SPEED;
  if (overflow > 0.0f)
  {
    rightOutput -= direction * overflow;
    leftOutput -= direction * overflow;
  }

  if (direction > 0)
  {
    rightOutput = constrain(rightOutput, 0.0f, MAX_MOTOR_SPEED);
    leftOutput = constrain(leftOutput, 0.0f, MAX_MOTOR_SPEED);
  }
  else
  {
    rightOutput = constrain(rightOutput, -MAX_MOTOR_SPEED, 0.0f);
    leftOutput = constrain(leftOutput, -MAX_MOTOR_SPEED, 0.0f);
  }

  const int rightSpeed = (int)lroundf(rightOutput);
  const int leftSpeed = (int)lroundf(leftOutput);
  runfd(rightSpeed, leftSpeed);
}

void runblock_encoder()
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  do
  {
    runfd(54, 51); // delay(2);
    Serial.print("Pulse1:");
    Serial.println(left_wheel_pulse_count);
  } while (left_wheel_pulse_count < 120); // ล้อหมุน  1  รอบ  = 120

  ao();
  // ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);  ao();
}

void goback_encoder(int goback) // ถอยหลังโดยใช้อนโค้อเดอร์
{
  if (goback <= 0)
  {
    ao();
    return;
  }

  ao();
  resetDrivePID();

  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();

  unsigned long lastLog = millis();
  long leftCount = 0;
  long rightCount = 0;

  while (true)
  {
    noInterrupts();
    leftCount = left_wheel_pulse_count;
    rightCount = right_wheel_pulse_count;
    interrupts();

    if ((leftCount + rightCount) / 2 >= goback)
      break;

    runEncoderBalancePID(-60);

    if (millis() - lastLog >= 100)
    {
      Serial.print("Reverse encoder L/R: ");
      Serial.print(leftCount);
      Serial.print(" / ");
      Serial.println(rightCount);
      lastLog = millis();
    }
  }

  ao();
  // ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);  ao();
}

void run_encoder(int wheel_count) // wheel_count is an encoder-pulse target, not laps.
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }

  const float BASE_SPEED = 60.0f;

  ao();
  resetDrivePID();

  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();

  unsigned long lastDisplayTime = millis();
  long leftCount = 0;
  long rightCount = 0;

  matrix.setTextSize(1);
  matrix.setTextWrap(false);
  matrix.setTextColor(LED_ON);
  matrix.setRotation(1);

  while (true)
  {
    // Snapshot both ISR counters together, then use their average for distance.
    noInterrupts();
    leftCount = left_wheel_pulse_count;
    rightCount = right_wheel_pulse_count;
    interrupts();

    const long averageCount = (leftCount + rightCount) / 2;
    if (averageCount >= wheel_count)
      break;
    const long countsRemaining = wheel_count - averageCount;
    const float baseSpeed = constrain((float)countsRemaining, 25.0f, BASE_SPEED);

    runEncoderBalancePID((int)baseSpeed);

    const unsigned long now = millis();
    if (now - lastDisplayTime >= 100)
    {
      Serial.print("Encoder L/R/avg: ");
      Serial.print(leftCount);
      Serial.print(" / ");
      Serial.print(rightCount);
      Serial.print(" / ");
      Serial.println(averageCount);

      matrix.clear();
      matrix.setCursor(0, 0);
      matrix.print(averageCount);
      matrix.writeDisplay();
      lastDisplayTime = now;
    }

  }

  ao();
  matrix.setRotation(0);
}

// Convenient distance API: 1.0 means one wheel revolution (286 pulses).
void run_encoder_laps(float laps)
{
  if (laps <= 0.0f)
  {
    ao();
    return;
  }

  const int targetCounts = (int)(laps * ENCODER_COUNTS_PER_WHEEL_LAP + 0.5f);
  run_encoder(targetCounts);
}

//////////////////////////////////////////////////////////////////////

void run_encoder2(int wheel_count)
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetDrivePID();

  do
  {
    readport();
    runEncoderBalancePID(60);
    Serial.print("Pulse1:");
    Serial.println(left_wheel_pulse_count);
  } while ((right_wheel_pulse_count < wheel_count)); // ล้อหมุน  1  รอบ  = 120    &&  ( port1 > ref1 && port2 > ref2 )

  // ao();
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0); // ao();
  delay(30);
}
///////////////////////////////////////////////////////////////////////

void run_encoder3(int speed_3, int wheel_count) // สำหรับ กำหนดความเร็วและวิ่งตามระยะทางโดยencoder ถอยหลังแล้วหยุด
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetDrivePID();

  do
  {
    readport();
    runEncoderBalancePID(speed_3);

    /*------โค้ดเดิม ------

        //runfd(50,51); //delay(2);
  if(( direct_degree3 >= 999  ) && ( direct_degree3 <= 1001  ) )  {runfd(speed_3,speed_3); }    //  runfd(60,61 );
  //else if( direct_degree <= 1002  ) {runfd(50, 51);  }
  else if( direct_degree3 > 1001 ) {runfd(speed_3+10, speed_3);  }   // {runfd(65, 25);  } runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเยนต์ซ้าย
  else if( direct_degree3 < 999  ) {runfd(speed_3, speed_3+10); }  // มอเตอร์ซ้ายช้า //runfd(50, 65); //direct_degree มากกว่า 1000  หุ่นยนต์ขวา
  //Serial.print("Pulse1:");
  //Serial.println(left_wheel_pulse_count);

  */
  } while ((right_wheel_pulse_count < wheel_count)); // ล้อหมุน  1  รอบ  = 120    &&  ( port1 > ref1 && port2 > ref2 )

  // ao();
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0); // ao();
  delay(30);
  ////////----------------------------------------------------------------------------------------------
  /*
          // กำหนดค่า Kp สำหรับจูนความนิ่ง (ถ้าส่ายให้ลด ถ้าไม่แก้ให้เพิ่ม)
      float Kp_gyro = 1.5;

      void run_encoder_pid(int target_speed, int target_dist) {
        // 1. Reset ค่าต่างๆ
        mpu.update();
        left_wheel_pulse_count = 0;
        right_wheel_pulse_count = 0;

        // 2. ล็อคค่ามุมเริ่มต้น (Target Angle)
        float start_angle = mpu.getAngleZ();
        float current_angle = start_angle;
        float error_angle = 0;
        int correction = 0;

        // 3. วิ่งจนกว่าจะถึงระยะ
        // ใช้ค่าเฉลี่ย 2 ล้อ หรือ ใช้ล้อใดล้อหนึ่งตามสะดวก (แนะนำล้อขวาตามโค้ดเดิม)
        while (right_wheel_pulse_count < target_dist) {
          mpu.update();
          current_angle = mpu.getAngleZ();

          // 4. คำนวณ Error (ค่าที่ผิดเพี้ยนไปจากมุมเริ่มต้น)
          error_angle = current_angle - start_angle;

          // 5. คำนวณค่าชดเชย (P-Control)
          // ถ้า Kp = 1.5 และเอียงไป 2 องศา -> correction = 3
          correction = (int)(error_angle * Kp_gyro);

          // 6. สั่งมอเตอร์ (ปรับความเร็วซ้ายขวาตามค่า Error)
          // หมายเหตุ: ต้องเช็คว่า runfd รับค่า motor ซ้าย,ขวา หรือ ขวา,ซ้าย
          // สูตรคือ: มอเตอร์ข้างนึง + correction, อีกข้าง - correction

          int motor_left = target_speed - correction;
          int motor_right = target_speed + correction; // อาจต้องบวก Offset ถ้ามอเตอร์ไม่เท่ากัน

          // คุมไม่ให้ความเร็วเกินช่วง 0-100 หรือ -100
          motor_left = constrain(motor_left, -100, 100);
          motor_right = constrain(motor_right, -100, 100);

          runfd(motor_left, motor_right);
        }

        // 7. Active Brake (เบรกหนึบ)
        // สั่งมอเตอร์กลับทางแป๊บเดียวเพื่อให้หยุดทันที
        runfd(-55, -55); // braking pulse
        delay(50);         // แค่ 0.05 วินาที (ปรับตามน้ำหนักหุ่น)
        ikb.motor(1, 1, 0);
        ikb.motor(2, 1, 0);
        delay(50);
      }

      */

  linestop();
}

////////////////////// PID //////////////////////////////////////

void run_encoder_headingPID(int baseSpeed, int wheel_count)
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetDrivePID();

  while (((left_wheel_pulse_count + right_wheel_pulse_count) / 2) < wheel_count)
  {
    runEncoderBalancePID(baseSpeed);
  }

  ao();
  delay(30);
}

//////////////////////////////////////////////////////////////////////

void run_encoder_bridge(int wheel_count) ///  สำหรับขึ้นสะพาน
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetDrivePID();

  do
  {
    readport();
    runEncoderBalancePID(55);

    Serial.print("Pulse1:");
    Serial.println(left_wheel_pulse_count);
  } while ((left_wheel_pulse_count < wheel_count) && (port1 > ref1 && port2 > ref2)); // ล้อหมุน  1  รอบ  = 120

  ao();
  // ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);  ao();
}

/////////////////////////////////////////////////////////////////
void run_encoder_ranad_compass_legacy(int speed_con, int wheel_count) // สำหรับ ถอยหลังข้ามทางตะเกียบ
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetDrivePID();

  do
  {
    readport();
    runEncoderBalancePID(speed_con);

    // runfd(50,51); //delay(2);
    if ((direct_degree >= 999) && (direct_degree <= 1001))
    {
      runfd(speed_con, speed_con + 1);
    } //  runfd(60,61 );
    // else if( direct_degree <= 1002  ) {runfd(50, 51);  }
    else if (direct_degree > 1001)
    {
      runfd(speed_con + 20, speed_con);
    } // {runfd(65, 25);  } runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเยนต์ซ้าย
    else if (direct_degree < 999)
    {
      runfd(speed_con, speed_con + 20);
    } // runfd(50, 65); //direct_degree มากกว่า 1000  หุ่นยนต์ขวา
    Serial.print("Pulse1:");
    Serial.println(left_wheel_pulse_count);
  } while ((right_wheel_pulse_count < wheel_count)); // ล้อหมุน  1  รอบ  = 120    &&  ( port1 > ref1 && port2 > ref2 )

  // ao();
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0); // ao();
  delay(30);
}

void run_encoder_ranad(int speed_con, int wheel_count)
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }

  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetDrivePID();

  while (right_wheel_pulse_count < wheel_count)
  {
    readport();
    runEncoderBalancePID(speed_con);
  }

  ao();
  delay(30);
}

////////////////////////////////////////////////////////////////////

// The measured 174-count target overshot 90 degrees; keep the trimmed value
// and independent left/right calibration points here.
const float RIGHT_COUNTS_PER_90_DEGREE_TURN = 165.0f;
const float LEFT_COUNTS_PER_90_DEGREE_TURN = 165.0f;

void turnEncoderDegrees(int degrees, bool turnRight)
{
  const float targetDegrees = fabsf((float)degrees);
  const float countsPer90Degrees = turnRight ? RIGHT_COUNTS_PER_90_DEGREE_TURN : LEFT_COUNTS_PER_90_DEGREE_TURN;
  const long targetCounts = (long)lroundf(targetDegrees * countsPer90Degrees / 90.0f);

  ao();
  if (targetCounts <= 0)
    return;

  const int minTurnSpeed = 40;
  const int maxTurnSpeed = 60;
  const long accelerationCounts = max(20L, targetCounts / 4L);
  const long decelerationCounts = max(30L, targetCounts / 2L);
  unsigned long timeoutMs = 3000UL;
  const unsigned long countTimeoutMs = (unsigned long)targetCounts * 100UL;
  if (countTimeoutMs > timeoutMs)
    timeoutMs = countTimeoutMs;

  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();

  const unsigned long startTime = millis();
  long counts = 0;
  bool targetReached = false;

  while (millis() - startTime < timeoutMs)
  {
    long leftCount;
    long rightCount;
    noInterrupts();
    leftCount = left_wheel_pulse_count;
    rightCount = right_wheel_pulse_count;
    interrupts();

    counts = (leftCount + rightCount) / 2;
    if (counts >= targetCounts)
    {
      targetReached = true;
      break;
    }

    const long countsRemaining = targetCounts - counts;
    const float accelerationRatio = constrain(
        (float)counts / (float)accelerationCounts, 0.0f, 1.0f);
    const float decelerationRatio = constrain(
        (float)countsRemaining / (float)decelerationCounts, 0.0f, 1.0f);
    const int accelerationSpeed = (int)lroundf(
        minTurnSpeed + (maxTurnSpeed - minTurnSpeed) * accelerationRatio);
    const int decelerationSpeed = (int)lroundf(
        minTurnSpeed + (maxTurnSpeed - minTurnSpeed) * sqrtf(decelerationRatio));
    const int baseSpeed = min(accelerationSpeed, decelerationSpeed);

    const float balance = constrain((float)(rightCount - leftCount) * 0.25f, -6.0f, 6.0f);
    const int rightSpeed = (int)lroundf(constrain(baseSpeed - balance, minTurnSpeed, maxTurnSpeed));
    const int leftSpeed = (int)lroundf(constrain(baseSpeed + balance, minTurnSpeed, maxTurnSpeed));

    if (turnRight)
    {
      ikb.motor(1, 1, rightSpeed);
      ikb.motor(2, 2, leftSpeed);
    }
    else
    {
      ikb.motor(1, 2, rightSpeed);
      ikb.motor(2, 1, leftSpeed);
    }

    delay(2);
  }

  ao();
  if (!targetReached)
  {
    Serial.print("Encoder turn timed out; counts=");
    Serial.print(counts);
    Serial.print(" target=");
    Serial.println(targetCounts);
  }
}

void turnEncoderRight(int degrees)
{
  turnEncoderDegrees(degrees, true);
}

void turnEncoderLeft(int degrees)
{
  turnEncoderDegrees(degrees, false);
}

// Keep the old function names working, now using both encoders and ramp-down.
void RR_encoder()
{
  turnEncoderRight(90);
}

void LL_encoder()
{
  turnEncoderLeft(90);
}

void RR2_encoder() // เลี้ยขวา  90 องศา ใช้เอนโค้ดเดอร์และเข็มทิศ   ***No Work
{
  // mpu6050.update();
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  // yawAngle1 = mpu6050.getAngleZ();   // old
  yawAngle1 = mpu.getAngleZ();
  // yawAngle = yawAngle - yawAngle;
  yawAngle2 = 0;        // yawAngle = mpu6050.getAngleZ();
  direct_degree = 1000; // set direct_degree เป็นค่าเริ่มต้น  1000

  ao();

  do
  {
    mpu.update();
    readport();
    yawAngle2 = mpu.getAngleZ();
    direct_degree = 1000 - yawAngle2; //  direct_degree = 1000 + (yawAngle2 - yawAngle1);
    // Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );
    ikb.motor(1, 1, 50);
    ikb.motor(2, 2, 51);
    // delay(220);//250
  } while (direct_degree < 1070);
  ao(); // while(left_wheel_pulse_count < 105 ); ao();

  /*
 while(1)
 {    mpu6050.update();
      readport();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 1000 - yawAngle2;  //direct_degree = 1000 + (yawAngle2 - yawAngle1);
        Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );
      // if(direct_degree <= 1070 ) {ikb.motor(1, 1, 50); ikb.motor(2, 2, 51);  }    //if(direct_degree >= 920 )
        //else if (direct_degree > 1073)  { ao(); break; }



 } // end  while
 */
  ao();

} // end RR_encoder

//////////////////////////////////////////////////

void menu_encoder()
{
  currentnumber = right_wheel_pulse_count;
  if (currentnumber - lastnumber >= 30)
  {
    lastnumber = currentnumber;
    // if (currentnumber > lastnumber)
    Serial.print("shownumber : ");
    menunumber++;
    Serial.println(menunumber);
  }
  if (menunumber > 10)
  {
    menunumber = 0;
  }

} // end menu_encoder()
//////////////////////////////////////////////////////////
/////// For test //////////////
void testStraightNoPID(int speed, int wheel_count)
{
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  while ((left_wheel_pulse_count + right_wheel_pulse_count) / 2 < wheel_count)
  {
    runfd(speed, speed);
  }
  ao();
}

///////////////////show encoder Left wheel //////////////////////////////////////////////

void show_left_wheel_count()
{
  ao();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  while (1)
  { /// 1 รอบ encoder  = 286

    // for (int y = 1; y >=0  ; y--) { //ให้วนรอบโดยกำหนดให้ X = 0 ถึง 9
    Serial.print("left_wheel_pulse_count = "); // พิมพ์ข้อมความส่งเข้าคอมพิวเตอร์ "X = "
    Serial.println(left_wheel_pulse_count);    // พิมพ์ค่าชองตัวแปร x
    matrix.setTextSize(1);
    matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
    matrix.setTextColor(LED_ON);
    matrix.setRotation(1);
    for (int8_t x = 7; x >= -20; x--)
    { // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
      matrix.clear();
      matrix.setCursor(0, 0);               // matrix.setCursor(0,0); ==> ไม่วิ่ง  matrix.setCursor(x,0); ==> วิ่ง
                                            //  matrix.print("sw1 press");           // ข้อความที่ต้องการให้วิ่ง
      matrix.print(left_wheel_pulse_count); // ข้อความที่ต้องการให้วิ่ง
      matrix.writeDisplay();
      // delay(30);
    }
    matrix.setRotation(0);
  }
} // end void

////////////////////////show encoder Right wheel////////////////////////////////////////////////

void show_right_wheel_count()
{
  ao();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  while (1)
  { /// 1 รอบ encoder  = 286

    // for (int y = 1; y >=0  ; y--) { //ให้วนรอบโดยกำหนดให้ X = 0 ถึง 9
    Serial.print("right_wheel_pulse_count = "); // พิมพ์ข้อมความส่งเข้าคอมพิวเตอร์ "X = "
    Serial.println(right_wheel_pulse_count);    // พิมพ์ค่าชองตัวแปร x
    matrix.setTextSize(1);
    matrix.setTextWrap(false); // we dont want text to wrap so it scrolls nicely
    matrix.setTextColor(LED_ON);
    matrix.setRotation(1);
    for (int8_t x = 7; x >= -20; x--)
    { // ทำให้ข้อความวิ่ง   (int8_t x=7; x>=-36; x--)
      matrix.clear();
      matrix.setCursor(0, 0);                // matrix.setCursor(0,0); ==> ไม่วิ่ง  matrix.setCursor(x,0); ==> วิ่ง
                                             //  matrix.print("sw1 press");           // ข้อความที่ต้องการให้วิ่ง
      matrix.print(right_wheel_pulse_count); // ข้อความที่ต้องการให้วิ่ง
      matrix.writeDisplay();
      // delay(30);
    }
    matrix.setRotation(0);

  } // end while
} // end void
