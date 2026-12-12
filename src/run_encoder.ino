void runfd(int motor1, int motor2);

struct EncoderPIDState
{
  float integral;
  float previousError;
  float filteredErrorRate;
  float currentBaseSpeed;
  float currentCorrection;
  unsigned long previousTimeUs;
};

static EncoderPIDState encoderPID = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static long encoderPIDStartDifference = 0;

static void readWheelEncoderCounts(long &leftCount, long &rightCount)
{
  noInterrupts();
  leftCount = left_wheel_pulse_count;
  rightCount = right_wheel_pulse_count;
  interrupts();
}

static int encoderApproachSpeed(int targetSpeed, long countsRemaining, long targetCounts)
{
  if (countsRemaining <= 0 || targetCounts <= 0 || targetSpeed == 0)
    return 0;

  const int direction = (targetSpeed < 0) ? -1 : 1;
  const int speedMagnitude = min(abs(targetSpeed), 60);
  const int minimumSpeed = min(speedMagnitude, 18);
  const long decelerationCounts = min(targetCounts, (long)speedMagnitude * 2L);
  if (decelerationCounts <= 0 || countsRemaining >= decelerationCounts)
    return direction * speedMagnitude;

  const float fade = (float)countsRemaining / (float)decelerationCounts;
  const int approachSpeed = minimumSpeed +
                            (int)lroundf((speedMagnitude - minimumSpeed) * fade);
  return direction * approachSpeed;
}

static int turnEncoderApproachSpeed(long countsRemaining, long targetCounts)
{
  if (countsRemaining <= 0 || targetCounts <= 0)
    return 0;

  const int minimumSpeed = 14;
  const int maximumSpeed = 75;
  const long decelerationCounts = min(targetCounts, (long)(maximumSpeed * 1.2f));
  if (countsRemaining >= decelerationCounts)
    return maximumSpeed;

  const float fade = (float)countsRemaining / (float)decelerationCounts;
  return minimumSpeed + (int)lroundf((maximumSpeed - minimumSpeed) * fade);
}

void resetEncoderPID()
{
  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  encoderPIDStartDifference = rightCount - leftCount;
  encoderPID.integral = 0.0f;
  encoderPID.previousError = 0.0f;
  encoderPID.filteredErrorRate = 0.0f;
  encoderPID.currentBaseSpeed = 0.0f;
  encoderPID.currentCorrection = 0.0f;
  encoderPID.previousTimeUs = micros();
}

// Retain the former API so existing callers can transition without breaking.
void resetHeadingPID(float targetYaw)
{
  (void)targetYaw;
  resetEncoderPID();
}
//Main
void runEncoderPID(int baseSpeed)
{
  const float KP = 3.0f;
  const float KI = 0.25f;
  const float KD = 0.03f;
  const float MOTOR_SPEED_LIMIT = 60.0f;
  const float MAX_CORRECTION = 14.0f;
  const float CORRECTION_SPEED_RATIO = 0.25f;
  const float INTEGRAL_LIMIT = 4.0f;
  const float ERROR_DEADBAND = 0.5f;
  const float ACCEL_LIMIT = 300.0f;
  const float ERROR_RATE_FILTER_SECONDS = 0.05f;
  const unsigned long LOOP_US = 10000UL;

  const unsigned long nowUs = micros();
  if (nowUs - encoderPID.previousTimeUs < LOOP_US)
    return;

  float dt = (nowUs - encoderPID.previousTimeUs) / 1000000.0f;
  encoderPID.previousTimeUs = nowUs;
  dt = constrain(dt, 0.005f, 0.05f);

  const float requestedSpeed = constrain((float)baseSpeed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  const float maxSpeedChange = ACCEL_LIMIT * dt;
  encoderPID.currentBaseSpeed += constrain(requestedSpeed - encoderPID.currentBaseSpeed, -maxSpeedChange, maxSpeedChange);

  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  float error = (float)(rightCount - leftCount - encoderPIDStartDifference);
  if (fabsf(error) < ERROR_DEADBAND)
    error = 0.0f;

  const float errorRate = (error - encoderPID.previousError) / dt;
  const float filterAlpha = dt / (ERROR_RATE_FILTER_SECONDS + dt);
  encoderPID.filteredErrorRate += filterAlpha * (errorRate - encoderPID.filteredErrorRate);
  encoderPID.previousError = error;

  const float direction = (encoderPID.currentBaseSpeed < 0.0f) ? -1.0f : 1.0f;
  const float correctionLimit = fminf(MAX_CORRECTION, fabsf(encoderPID.currentBaseSpeed) * CORRECTION_SPEED_RATIO);
  const float pTerm = KP * error;
  const float dTerm = KD * encoderPID.filteredErrorRate;
  const float unsaturated = pTerm + encoderPID.integral + dTerm;
  if (fabsf(unsaturated) < correctionLimit || (unsaturated * error) < 0.0f)
    encoderPID.integral = constrain(encoderPID.integral + KI * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  encoderPID.currentCorrection = constrain(pTerm + encoderPID.integral + dTerm, -correctionLimit, correctionLimit);

  const float signedCorrection = direction * encoderPID.currentCorrection;
  const int rightSpeed = (int)lroundf(constrain(encoderPID.currentBaseSpeed - signedCorrection, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT));
  const int leftSpeed = (int)lroundf(constrain(encoderPID.currentBaseSpeed + signedCorrection, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT));
  runfd(rightSpeed - 2, leftSpeed);
}

void runHeadingPID(int baseSpeed)
{
  runEncoderPID(baseSpeed);
}

void runblock_encoder()
{
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= ENCODER_COUNTS_PER_WHEEL_LAP)
      break;
    runEncoderPID(encoderApproachSpeed(60, ENCODER_COUNTS_PER_WHEEL_LAP - (leftCount + rightCount) / 2,
                                       ENCODER_COUNTS_PER_WHEEL_LAP));
  }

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
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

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

    const long countsRemaining = goback - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(-60, countsRemaining, goback));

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
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  unsigned long lastDisplayTime = millis();
  long leftCount = 0;
  long rightCount = 0;

  matrix.setTextSize(1);
  matrix.setTextWrap(false);
  matrix.setTextColor(LED_ON);
  matrix.setRotation(1);

  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);

    const long averageCount = (leftCount + rightCount) / 2;
    if (averageCount >= wheel_count)
      break;
    const long countsRemaining = wheel_count - averageCount;
    runEncoderPID(encoderApproachSpeed((int)BASE_SPEED, countsRemaining, wheel_count));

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
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(60, countsRemaining, wheel_count));
    Serial.print("Pulse1:");
    Serial.println(leftCount);
  }

  // ao();
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0); // ao();
  delay(30);
}
///////////////////////////////////////////////////////////////////////

void run_encoder3(int speed_3, int wheel_count) // สำหรับ กำหนดความเร็วและวิ่งตามระยะทางโดยencoder ถอยหลังแล้วหยุด
{
  if (wheel_count <= 0 || speed_3 <= 0)
  {
    ao();
    return;
  }

  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(speed_3, countsRemaining, wheel_count));
  }

  // ao();
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0); // ao();
  delay(30);
  linestop();
  ao();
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

  //============== เจอเส้นดำ หลังถอยหลังแล้วตั้งลำ ==========================================

  ao();
}

////////////////////// PID //////////////////////////////////////

void run_encoder_headingPID(int baseSpeed, int wheel_count)
{
  if (wheel_count <= 0)
  {
    ao();
    return;
  }

  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(baseSpeed, countsRemaining, wheel_count));
  }

  ao();
  delay(30);
}

//////////////////////////////////////////////////////////////////////

void run_encoder_bridge(int wheel_count) ///  สำหรับขึ้นสะพาน
{
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count || !(port1 > ref1 && port2 > ref2))
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(55, countsRemaining, wheel_count));

    Serial.print("Pulse1:");
    Serial.println(leftCount);
  }

  ao();
  // ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);  ao();
}

/////////////////////////////////////////////////////////////////
void run_encoder_ranad(int speed_con, int wheel_count) // สำหรับ ถอยหลังข้ามทางตะเกียบ
{
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();
  resetEncoderPID();

  long leftCount;
  long rightCount;
  while (true)
  {
    readport();
    readWheelEncoderCounts(leftCount, rightCount);
    if ((leftCount + rightCount) / 2 >= wheel_count)
      break;
    const long countsRemaining = wheel_count - (leftCount + rightCount) / 2;
    runEncoderPID(encoderApproachSpeed(speed_con, countsRemaining, wheel_count));

    Serial.print("Pulse1:");
    Serial.println(leftCount);
  }

  // ao();
  ikb.motor(1, 1, 0);
  ikb.motor(2, 1, 0); // ao();
  delay(30);
}
////////////////////////////////////////////////////////////////////

// Estimated from 286 counts producing about 110 degrees in a one-wheel turn.
// Opposite-wheel pivoting needs about half that travel from each wheel.
const float RIGHT_COUNTS_PER_90_DEGREE_TURN = 117.0f;
const float LEFT_COUNTS_PER_90_DEGREE_TURN = 117.0f;

void turnEncoderDegrees(int degrees, bool turnRight)
{
  const float targetDegrees = (float)abs(degrees);
  const float countsPer90Degrees = turnRight ? RIGHT_COUNTS_PER_90_DEGREE_TURN : LEFT_COUNTS_PER_90_DEGREE_TURN;
  const int targetCounts = (int)(targetDegrees * countsPer90Degrees / 90.0f + 0.5f);
  if (targetCounts <= 0)
  {
    ao();
    return;
  }

  ao();
  delay(100);
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();

  const unsigned long turnStart = millis();
  const unsigned long timeoutMs = (unsigned long)max(4000, targetCounts * 40);
  const float TURN_ACCELERATION_PER_SECOND = 240.0f;
  const float TURN_MAX_MOTOR_SPEED = 75.0f;
  const float WHEEL_BALANCE_GAIN = 0.5f;
  const unsigned long CONTROL_INTERVAL_US = 10000UL;
  float currentTurnSpeed = 0.0f;
  unsigned long previousTimeUs = micros();
  long leftCount = 0;
  long rightCount = 0;
  bool reachedTarget = false;

  while (millis() - turnStart < timeoutMs)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    const long countsCompleted = min(leftCount, rightCount);
    const long countsRemaining = targetCounts - countsCompleted;
    if (countsRemaining <= 0)
    {
      reachedTarget = true;
      break;
    }

    const unsigned long nowUs = micros();
    const unsigned long elapsedUs = nowUs - previousTimeUs;
    if (elapsedUs < CONTROL_INTERVAL_US)
    {
      delay(1);
      continue;
    }

    previousTimeUs = nowUs;
    const float dt = constrain(elapsedUs / 1000000.0f, 0.005f, 0.05f);
    const float requestedSpeed = (float)turnEncoderApproachSpeed(countsRemaining, targetCounts);
    const float maxSpeedChange = TURN_ACCELERATION_PER_SECOND * dt;
    currentTurnSpeed += constrain(requestedSpeed - currentTurnSpeed,
                                  -maxSpeedChange, maxSpeedChange);
    const float balance = constrain((leftCount - rightCount) * WHEEL_BALANCE_GAIN,
                                    -currentTurnSpeed * 0.5f, currentTurnSpeed * 0.5f);
    const int leftSpeed = (int)lroundf(constrain(currentTurnSpeed - balance,
                                                  0.0f, TURN_MAX_MOTOR_SPEED));
    const int rightSpeed = (int)lroundf(constrain(currentTurnSpeed + balance,
                                                   0.0f, TURN_MAX_MOTOR_SPEED));

    if (turnRight)
    {
      ikb.motor(1, 1, leftSpeed);
      ikb.motor(2, 2, rightSpeed);
    }
    else
    {
      ikb.motor(1, 2, leftSpeed);
      ikb.motor(2, 1, rightSpeed);
    }
  }

  ao();
  if (!reachedTarget)
  {
    Serial.print("Encoder turn timed out, left/right counts: ");
    Serial.print(leftCount);
    Serial.print(" / ");
    Serial.println(rightCount);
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

// Keep the old function names working with the encoder-balanced pivot controller.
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
