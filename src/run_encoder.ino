void runfd(int motor1, int motor2);

struct HeadingPIDState
{
  float integral;
  float previousError;
  float filteredErrorRate;
  float currentBaseSpeed;
  unsigned long previousTimeUs;
  float previousAverageCount;
  float pulseRate;
};

struct HeadingPIDState
{
  float targetYaw;
  float filteredYawRate;
};

static EncoderPIDState encoderPID{};
static HeadingPIDState headingPID = {0.0f, 0.0f};
static long encoderPIDStartDifference = 0;
static const float DRIVE_ACCELERATION = 260.0f;
static const float DRIVE_DECELERATION = 450.0f;
static const int MIN_APPROACH_SPEED = 18;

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
  const int speedMagnitude = abs(constrain(targetSpeed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT));
  const int minimumSpeed = min(speedMagnitude, MIN_APPROACH_SPEED);
  const float pulsesPerSpeed = 12.0f;
  const int brakingSpeed = (int)lroundf(sqrtf(2.0f * DRIVE_DECELERATION * countsRemaining / pulsesPerSpeed));
  return direction * constrain(brakingSpeed, minimumSpeed, speedMagnitude);
}

static bool encoderDistanceReached(long countsRemaining, long targetCounts)
{
  const float speed = fabsf(encoderPID.currentBaseSpeed);
  const float stoppingCounts = encoderPID.pulseRate * (0.06f + speed / (2.0f * DRIVE_DECELERATION));
  return countsRemaining <= 0 ||
         (speed <= MIN_APPROACH_SPEED + 6 && countsRemaining <= fminf(targetCounts * 0.25f, stoppingCounts));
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
  encoderPID.previousAverageCount = (leftCount + rightCount) * 0.5f;
  encoderPID.pulseRate = 0.0f;
  encoderPID.previousTimeUs = micros();

  updateCompass();
  headingPID.targetYaw = getCompassYaw();
  headingPID.filteredYawRate = 0.0f;
}

void resetHeadingPID(float targetYaw)
{
<<<<<<< HEAD
  headingPID.targetYaw = targetYaw;
  headingPID.integral = 0.0f;
  headingPID.filteredGyro = 0.0f;
  headingPID.currentBaseSpeed = 0.0f;
  headingPID.currentCorrection = 0.0f;
  headingPID.previousTimeUs = micros();
}
<<<<<<< HEAD

void runHeadingPID(int baseSpeed)
=======
//Main
=======
  resetEncoderPID();
  headingPID.targetYaw = targetYaw;
}

>>>>>>> Program_Track
void runEncoderPID(int baseSpeed)
>>>>>>> Program_Track
{
  const float ENCODER_KP = 8.0f;
  const float ENCODER_KI = 0.2f;
  const float ENCODER_KD = 0.15f;
  const float HEADING_KP = 1.8f;
  const float HEADING_KD = 0.15f;
  const float MAX_ENCODER_CORRECTION = 10.0f;
  const float MAX_HEADING_CORRECTION = 14.0f;
  const float MAX_TOTAL_CORRECTION = 20.0f;
  const float CORRECTION_SPEED_RATIO = 0.30f;
  const float INTEGRAL_LIMIT = 2.0f;
  const float ERROR_DEADBAND = 1.0f;
  const float ERROR_RATE_FILTER_SECONDS = 0.05f;
  const unsigned long LOOP_US = 10000UL;

  const unsigned long nowUs = micros();
  if (nowUs - encoderPID.previousTimeUs < LOOP_US)
    return;

  const float elapsed = (nowUs - encoderPID.previousTimeUs) / 1000000.0f;
  encoderPID.previousTimeUs = nowUs;
  if (!updateCompass())
  {
    if (!compassSampleIsRecent())
      runfd(0, 0);
    return;
  }
  const float dt = constrain(elapsed, 0.005f, 0.05f);

  const float requestedSpeed = constrain(baseSpeed, -MOTOR_SPEED_LIMIT, MOTOR_SPEED_LIMIT);
  const bool accelerating = requestedSpeed * encoderPID.currentBaseSpeed >= 0.0f &&
                            fabsf(requestedSpeed) > fabsf(encoderPID.currentBaseSpeed);
  const float rampRate = accelerating ? DRIVE_ACCELERATION : DRIVE_DECELERATION;
  const float maxSpeedChange = rampRate * dt;
  encoderPID.currentBaseSpeed += constrain(requestedSpeed - encoderPID.currentBaseSpeed, -maxSpeedChange, maxSpeedChange);

  long leftCount;
  long rightCount;
  readWheelEncoderCounts(leftCount, rightCount);
  const float averageCount = (leftCount + rightCount) * 0.5f;
  const float pulseRate = (averageCount - encoderPID.previousAverageCount) / elapsed;
  encoderPID.previousAverageCount = averageCount;
  encoderPID.pulseRate += dt / (0.05f + dt) * (pulseRate - encoderPID.pulseRate);
  float error = (float)(rightCount - leftCount - encoderPIDStartDifference);
  if (fabsf(error) <= ERROR_DEADBAND)
    error = 0.0f;

  const float errorRate = (error - encoderPID.previousError) / dt;
  const float filterAlpha = dt / (ERROR_RATE_FILTER_SECONDS + dt);
  encoderPID.filteredErrorRate += filterAlpha * (errorRate - encoderPID.filteredErrorRate);
  encoderPID.previousError = error;

  float headingError = getCompassYaw() - headingPID.targetYaw;
  while (headingError > 180.0f)
    headingError -= 360.0f;
  while (headingError < -180.0f)
    headingError += 360.0f;
  if (fabsf(headingError) < 0.6f)
    headingError = 0.0f;
  const float headingRateAlpha = dt / (0.05f + dt);
  headingPID.filteredYawRate += headingRateAlpha *
                                (getCompassRate() - headingPID.filteredYawRate);
  const float headingRate = headingPID.filteredYawRate;

  const float direction = (encoderPID.currentBaseSpeed < 0.0f) ? -1.0f : 1.0f;
  const float encoderCorrectionLimit = fminf(MAX_ENCODER_CORRECTION,
                                              fabsf(encoderPID.currentBaseSpeed) * CORRECTION_SPEED_RATIO);
  const float encoderPTerm = ENCODER_KP * error;
  const float encoderDTerm = ENCODER_KD * encoderPID.filteredErrorRate;
  const float encoderUnsaturated = encoderPTerm + encoderPID.integral + encoderDTerm;
  if (fabsf(encoderUnsaturated) < encoderCorrectionLimit || (encoderUnsaturated * error) < 0.0f)
    encoderPID.integral = constrain(encoderPID.integral + ENCODER_KI * error * dt,
                                    -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  encoderPID.currentCorrection = constrain(encoderPTerm + encoderPID.integral + encoderDTerm,
                                           -encoderCorrectionLimit, encoderCorrectionLimit);

  const float headingPTerm = HEADING_KP * headingError;
  const float headingCorrection = constrain(headingPTerm + HEADING_KD * headingRate,
                                            -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION);
  const float totalCorrectionLimit = fminf(MAX_TOTAL_CORRECTION,
                                            fabsf(encoderPID.currentBaseSpeed) * 0.45f);
  const float signedCorrection = direction *
                                constrain(encoderPID.currentCorrection - headingCorrection,
                                           -totalCorrectionLimit, totalCorrectionLimit);
  float rightSpeed = encoderPID.currentBaseSpeed - signedCorrection;
  float leftSpeed = encoderPID.currentBaseSpeed + signedCorrection;
  const float peakSpeed = fmaxf(fabsf(rightSpeed), fabsf(leftSpeed));
  if (peakSpeed > MOTOR_SPEED_LIMIT)
  {
    const float scale = MOTOR_SPEED_LIMIT / peakSpeed;
    rightSpeed *= scale;
    leftSpeed *= scale;
  }
  const int rightCommand = (int)lroundf(rightSpeed);
  const int trim = requestedSpeed == 0.0f ? 0 : min(2, MOTOR_SPEED_LIMIT - abs(rightCommand));
  runfd(rightCommand - trim, (int)lroundf(leftSpeed));
}

void runHeadingPID(int baseSpeed)
{
  runEncoderPID(baseSpeed);
}

static void waitForDriveToSettle()
{
  long lastLeft;
  long lastRight;
  readWheelEncoderCounts(lastLeft, lastRight);
  const unsigned long startedAt = millis();
  unsigned long stillSince = startedAt;
  while (millis() - startedAt < 220 && millis() - stillSince < 30)
  {
    delay(5);
    updateCompass();
    long left;
    long right;
    readWheelEncoderCounts(left, right);
    if (left != lastLeft || right != lastRight)
    {
      lastLeft = left;
      lastRight = right;
      stillSince = millis();
    }
  }
}

void stopEncoderDrive()
{
  const unsigned long brakingSince = millis();
  while (encoderPID.currentBaseSpeed != 0.0f && millis() - brakingSince < 300)
  {
    runEncoderPID(0);
    delay(5);
  }
  runfd(0, 0);
  encoderPID.currentBaseSpeed = 0.0f;
  waitForDriveToSettle();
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
  mpu.update();
  resetHeadingPID(mpu.getAngleZ());

  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();

  unsigned long lastLog = millis();
  long leftCount = 0;
  long rightCount = 0;

  while (true)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    const long averageCount = (leftCount + rightCount) / 2;
    const long countsRemaining = goback - averageCount;

    if (encoderDistanceReached(countsRemaining, goback))
    {
      stopEncoderDrive();
      break;
    }

    runEncoderPID(encoderApproachSpeed(-60, countsRemaining, goback));

    if (millis() - lastLog >= 100)
    {
      Serial.print("Reverse encoder L/R: ");
      Serial.print(leftCount);
      Serial.print(" / ");
      Serial.println(rightCount);
      lastLog = millis();
    }

    delay(1);
  }

  // ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);  ao();
}

void run_encoder(int wheel_count)
{
  run_encoder(wheel_count, 60);
}

void run_encoder(int wheel_count, int baseSpeed) // wheel_count is an encoder-pulse target, not laps.
{
  if (wheel_count <= 0 || baseSpeed <= 0)
  {
    ao();
    return;
  }

  const int boundedBaseSpeed = constrain(baseSpeed, 1, 100);

  ao();
  mpu.update();
  resetHeadingPID(mpu.getAngleZ());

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
    mpu.update();

    // Snapshot both ISR counters together, then use their average for distance.
    noInterrupts();
    leftCount = left_wheel_pulse_count;
    rightCount = right_wheel_pulse_count;
    interrupts();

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
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetHeadingPID(mpu.getAngleZ());

  do
  {
    readport();
    runHeadingPID(60);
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
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetHeadingPID(mpu.getAngleZ());
  int direct_degree3 = 1000;

  do
  {
    readport();
    runHeadingPID(speed_3);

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

  //============== เจอเส้นดำ หลังถอยหลังแล้วตั้งลำ ==========================================

  linestop();
  ao();
  yawAngle1 = mpu.getAngleZ();
  unsigned long t2 = millis();

  while (millis() - t2 < 1000) // time out 1 sec
  {
    mpu.update();
    readport();
    yawAngle2 = mpu.getAngleZ();
    direct_degree3 = 1000 + (yawAngle2 - yawAngle1); // เข็มทิศ หมุนขวาค่าลด  หมุนซ้าย ค่าเพิ่ม

    // runfd(50,51); //delay(2);
    if ((direct_degree3 >= 999) && (direct_degree3 <= 1001))
    {
      ao();
      break;
    }
    else if (direct_degree3 > 1001)
    {
      ikb.motor(2, 2, 25);
    }
    else if (direct_degree3 < 999)
    {
      ikb.motor(2, 1, 30);
    }
  }

  ao();
}

////////////////////// PID //////////////////////////////////////

void run_encoder_headingPID(int baseSpeed, int wheel_count)
{
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetHeadingPID(calibrateYaw());

  while (((left_wheel_pulse_count + right_wheel_pulse_count) / 2) < wheel_count)
  {
    runHeadingPID(baseSpeed);
  }

  ao();
  delay(30);
}

//////////////////////////////////////////////////////////////////////

void run_encoder_bridge(int wheel_count) ///  สำหรับขึ้นสะพาน
{
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  yawAngle1 = mpu.getAngleZ();
  // yawAngle = yawAngle - yawAngle;
  yawAngle2 = 0;        // yawAngle = mpu6050.getAngleZ();
  direct_degree = 1000; // set direct_degree เป็นค่าเริ่มต้น  1000

  do
  {
    mpu.update();
    readport();
    yawAngle2 = mpu.getAngleZ();
    direct_degree = 1000 + (yawAngle2 - yawAngle1);

    // runfd(50,51); //delay(2);
    if ((direct_degree >= 999) && (direct_degree <= 1001))
    {
      runfd(55, 55);
    }
    // else if( direct_degree <= 1002  ) {runfd(50, 51);  }
    else if (direct_degree > 1001)
    {
      runfd(55, 30);
    } // runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเบนซ้าย
    else if (direct_degree < 999)
    {
      runfd(30, 55);
    } // runfd(50, 65); //direct_degree มากกว่า 1000  หุ่นเบนขวา

    Serial.print("Pulse1:");
    Serial.println(left_wheel_pulse_count);
  } while ((left_wheel_pulse_count < wheel_count) && (port1 > ref1 && port2 > ref2)); // ล้อหมุน  1  รอบ  = 120

  ao();
  // ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);  ao();
}

/////////////////////////////////////////////////////////////////
void run_encoder_ranad(int speed_con, int wheel_count) // สำหรับ ถอยหลังข้ามทางตะเกียบ
{
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  yawAngle1 = mpu.getAngleZ();
  // yawAngle = yawAngle - yawAngle;
  yawAngle2 = 0;        // yawAngle = mpu6050.getAngleZ();
  direct_degree = 1000; // set direct_degree เป็นค่าเริ่มต้น  1000

  do
  {
    mpu.update();
    readport();
    yawAngle2 = mpu.getAngleZ();
    direct_degree = 1000 + (yawAngle2 - yawAngle1); // เข็มทิศ หมุนขวาค่าลด  หมุนซ้าย ค่าเพิ่ม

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
////////////////////////////////////////////////////////////////////

static void setPivotTurn(bool turnRight, int speed)
{
  if (speed <= 0)
  {
    ikb.motor(1, 1, 0);
    ikb.motor(2, 1, 0);
    return;
  }

  if (turnRight)
  {
    ikb.motor(1, 1, speed);
    ikb.motor(2, 2, speed);
  }
  else
  {
    ikb.motor(1, 2, speed);
    ikb.motor(2, 1, speed);
  }
}

void turnGyroDegrees(float degrees, bool turnRight)
{
  const float targetDegrees = fabsf(degrees);
  if (targetDegrees < 0.5f)
  {
    ao();
    return;
  }

  ao();
<<<<<<< HEAD
  noInterrupts();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  interrupts();

  const unsigned long turnStart = millis();
  const unsigned long timeoutMs = (unsigned long)max(4000, targetCounts * 40);
  long leftCount = 0;
  long rightCount = 0;

  while (millis() - turnStart < timeoutMs)
  {
    readWheelEncoderCounts(leftCount, rightCount);
    const long averageCount = (leftCount + rightCount) / 2;
    const long countsRemaining = targetCounts - averageCount;
    if (countsRemaining <= 0)
    {
      reachedTarget = true;
      break;
    }

    const int turnSpeed = turnEncoderApproachSpeed(countsRemaining, targetCounts);
    const float balance = constrain((float)(rightCount - leftCount) * 0.35f, -8.0f, 8.0f);
    const int rightSpeed = (int)constrain(turnSpeed - balance, 0, 70);
    const int leftSpeed = (int)constrain(turnSpeed + balance, 0, 70);
=======
  delay(200);
  if (!updateCompass())
  {
    Serial.println("Gyro read failed before turn");
    return;
  }
  float previousYaw = getCompassYaw();
  float turnedDegrees = 0.0f;
  float turnSign = 0.0f;

  const unsigned long turnStart = millis();
  const unsigned long timeoutMs = (unsigned long)max(5000.0f, targetDegrees * 100.0f + 3000.0f);
  const unsigned long CONTROL_INTERVAL_US = 10000UL;
  const float TURN_KP = 1.2f;
  const float TURN_MIN_SPEED = 30.0f;
  const float TURN_MAX_SPEED = 70.0f;
  const float TURN_TOLERANCE = 0.5f;
  const float TURN_ACCELERATION_RATE = 1200.0f;
  const float TURN_DECELERATION_RATE = 1500.0f;
  const float BRAKE_LEAD_SECONDS = 0.04f;
  unsigned long previousTimeUs = micros();
  float currentTurnSpeed = 0.0f;
  bool reachedTarget = false;

  while (millis() - turnStart < timeoutMs)
  {
    const unsigned long nowUs = micros();
    const unsigned long elapsedUs = nowUs - previousTimeUs;
    if (elapsedUs < CONTROL_INTERVAL_US)
    {
      delay(1);
      continue;
    }

    previousTimeUs = nowUs;
    if (!updateCompass())
    {
      if (!compassSampleIsRecent())
      {
        Serial.println("Gyro signal lost during turn");
        ao();
        return;
      }
      continue;
    }
    const float currentYaw = getCompassYaw();
    float yawChange = currentYaw - previousYaw;
    if (yawChange > 180.0f)
      yawChange -= 360.0f;
    else if (yawChange < -180.0f)
      yawChange += 360.0f;
    previousYaw = currentYaw;
    turnedDegrees += yawChange;
>>>>>>> Program_Track

    if (turnSign == 0.0f && fabsf(turnedDegrees) >= 1.0f)
      turnSign = (turnedDegrees > 0.0f) ? 1.0f : -1.0f;

    if (turnSign == 0.0f)
    {
<<<<<<< HEAD
      ikb.motor(1, 1, rightSpeed);
      ikb.motor(2, 2, leftSpeed);
=======
      currentTurnSpeed = fminf(TURN_MAX_SPEED,
                               currentTurnSpeed + TURN_ACCELERATION_RATE * (elapsedUs / 1000000.0f));
      setPivotTurn(turnRight, (int)lroundf(currentTurnSpeed));
      delay(1);
      continue;
>>>>>>> Program_Track
    }

    const float progress = turnedDegrees * turnSign;
    const float remainingDegrees = targetDegrees - progress;
    const float rateTowardTarget = getCompassRate() * turnSign;
    const float brakingDistance = fmaxf(TURN_TOLERANCE,
                                        rateTowardTarget * BRAKE_LEAD_SECONDS);
    if (remainingDegrees <= brakingDistance)
    {
<<<<<<< HEAD
      ikb.motor(1, 2, rightSpeed);
      ikb.motor(2, 1, leftSpeed);
=======
      reachedTarget = true;
      break;
>>>>>>> Program_Track
    }

    const int speed = (int)lroundf(constrain(TURN_KP * remainingDegrees,
                                             TURN_MIN_SPEED, TURN_MAX_SPEED));
    const float turnRampRate = speed > currentTurnSpeed
                                   ? TURN_ACCELERATION_RATE
                                   : TURN_DECELERATION_RATE;
    currentTurnSpeed += constrain((float)speed - currentTurnSpeed,
                                  -turnRampRate * (elapsedUs / 1000000.0f),
                                  turnRampRate * (elapsedUs / 1000000.0f));
    setPivotTurn(turnRight, (int)lroundf(currentTurnSpeed));
    delay(1);
  }

  ao();
<<<<<<< HEAD
=======
  if (!reachedTarget)
  {
    Serial.print("Gyro turn timed out at ");
    Serial.print(turnedDegrees * turnSign);
    Serial.print(" of ");
    Serial.print(targetDegrees);
    Serial.println(" degrees");
  }
>>>>>>> Program_Track
}

void turnEncoderDegrees(int degrees, bool turnRight)
{
  turnGyroDegrees((float)abs(degrees), turnRight);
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
  updateCompass();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  // yawAngle1 = mpu6050.getAngleZ();   // old
  yawAngle1 = getCompassYaw();
  // yawAngle = yawAngle - yawAngle;
  yawAngle2 = 0;        // yawAngle = mpu6050.getAngleZ();
  direct_degree = 1000; // set direct_degree เป็นค่าเริ่มต้น  1000

  ao();

  do
  {
    updateCompass();
    readport();
    yawAngle2 = getCompassYaw();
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
