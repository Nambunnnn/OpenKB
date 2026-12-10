void runfd(int motor1, int motor2);

struct HeadingPIDState
{
  float targetYaw;
  float integral;
  float previousError;
  float filteredDerivative;
  float currentBaseSpeed;
  float currentCorrection;
  unsigned long previousTime;
};

static HeadingPIDState headingPID = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0};

void resetHeadingPID(float targetYaw)
{
  headingPID.targetYaw = targetYaw;
  headingPID.integral = 0.0f;
  headingPID.previousError = 0.0f;
  headingPID.filteredDerivative = 0.0f;
  headingPID.currentBaseSpeed = 0.0f;
  headingPID.currentCorrection = 0.0f;
  headingPID.previousTime = millis();
}

void runHeadingPID(int baseSpeed)
{
  const float KP = 1.3f;
  const float KI = 0.0f;
  const float KD = 0.08f;
  const float MAX_CORRECTION = 30.0f;

  mpu.update();
  const unsigned long now = millis();
  float dt = (now - headingPID.previousTime) / 1000.0f;
  if (dt < 0.01f)
    dt = 0.01f;
  headingPID.previousTime = now;

  // Limit acceleration to reduce wheel lift when starting or speeding up.
  const float requestedSpeed = (float)baseSpeed;
  const float maxSpeedChange = 70.0f * dt; // acceleration limit in motor power points per second
  if (fabsf(requestedSpeed) > fabsf(headingPID.currentBaseSpeed) &&
      (requestedSpeed == 0.0f || headingPID.currentBaseSpeed == 0.0f ||
       ((requestedSpeed > 0.0f) == (headingPID.currentBaseSpeed > 0.0f))))
  {
    const float difference = requestedSpeed - headingPID.currentBaseSpeed;
    headingPID.currentBaseSpeed += constrain(difference, -maxSpeedChange, maxSpeedChange);
  }
  else
  {
    headingPID.currentBaseSpeed = requestedSpeed;
  }

  float error = headingPID.targetYaw - mpu.getAngleZ();
  if (fabsf(error) < 0.4f)
    error = 0.0f;
  headingPID.integral += error * dt;
  headingPID.integral = constrain(headingPID.integral, -10.0f, 10.0f);

  const float derivative = (error - headingPID.previousError) / dt;
  headingPID.filteredDerivative = 0.8f * headingPID.filteredDerivative + 0.2f * derivative;
  headingPID.previousError = error;

  // Never let steering correction reverse one wheel during a straight run.
  const float correctionLimit = min(MAX_CORRECTION, fabsf(headingPID.currentBaseSpeed) * 0.35f);
  float targetCorrection = KP * error + KI * headingPID.integral + KD * headingPID.filteredDerivative;
  targetCorrection = constrain(targetCorrection, -correctionLimit, correctionLimit);

  // Smooth steering changes to reduce left-right oscillation.
  const float maxCorrectionChange = 100.0f * dt;
  const float correctionChange = targetCorrection - headingPID.currentCorrection;
  headingPID.currentCorrection += constrain(correctionChange, -maxCorrectionChange, maxCorrectionChange);
  headingPID.currentCorrection = constrain(headingPID.currentCorrection, -correctionLimit, correctionLimit);

  const float direction = (headingPID.currentBaseSpeed < 0) ? -1.0f : 1.0f;
  const int rightSpeed = (int)constrain(headingPID.currentBaseSpeed + direction * headingPID.currentCorrection, -100.0f, 100.0f);
  const int leftSpeed = (int)constrain(headingPID.currentBaseSpeed - direction * headingPID.currentCorrection, -100.0f, 100.0f);
  runfd(rightSpeed, leftSpeed);
  delay(10);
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
  // mpu6050.update();
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;
  resetHeadingPID(mpu.getAngleZ());

  ao();

  do
  {
    readport();
    runHeadingPID(-40);

    Serial.print("Pulse1:");
    Serial.println(left_wheel_pulse_count);
  } while (right_wheel_pulse_count < goback); // ล้อหมุน  1  รอบ  = 120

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
    const float baseSpeed = constrain((float)countsRemaining, 25.0f, BASE_SPEED);

    runHeadingPID((int)baseSpeed);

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
        runfd(-100, -100); // กระชากถอยหลังเต็มกำลัง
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
      runfd(70, 71);
    }
    // else if( direct_degree <= 1002  ) {runfd(50, 51);  }
    else if (direct_degree > 1001)
    {
      runfd(75, 30);
    } // runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเบนซ้าย
    else if (direct_degree < 999)
    {
      runfd(30, 71);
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

void RR_encoder() // เลี้ยขวา  90 องศา ใช้เอนโค้ดเดอร์
{
  ao();

  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  do
  {
    ikb.motor(1, 1, 70); // 80 ขวา
    ikb.motor(2, 2, 71); // 81 ซ้าย
                         //  delay(220);//250
  } while (right_wheel_pulse_count < 70); // ล้อหมุนถึง 100  จะหยุดหมุน  250 ** og value is 90

  ao();

} // end RR_encoder

///////////////////////////////////////////////////////////////

void LL_encoder() // เลี้ยวซ้าย  90 องศา ใช้เอนโค้ดเดอร์
{
  ao();

  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  do
  {
    ikb.motor(1, 2, 70); // 50
    ikb.motor(2, 1, 71);
    // delay(220);//250
  } while (left_wheel_pulse_count < 70); // ล้อหมุนถึง 100  จะหยุดหมุน  **og value is 251

  ao();

} // end LL_encoder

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
