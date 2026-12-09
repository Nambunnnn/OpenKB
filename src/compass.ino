//////////////////////////////// เพิ่มฟังก์ชัน Calibrate Heading  ป้องกันการไหลค่าของเข็มทิศ//////////////////////

float calibrateYaw()
{
  float sum = 0;
  for(int i=0;i<50;i++)
  {
    mpu.update();
    sum += mpu.getAngleZ();
    delay(5);
  }
  return sum / 50.0;
}

///////////////////////////////////////////////////////////////////////////////////////////////

void runcompass( int wheel_pulse)   //  Ok  good วิ่งตรงโดยใช้เข็มทิศ กำหนดหยุดโดยวัดการหมุนนของล้อ *แต่ไม่หยุด
{
   //mpu6050.update();
   mpu.update();
   left_wheel_pulse_count = 0;  
   right_wheel_pulse_count = 0; 
   
   //yawAngle1 = mpu6050.getAngleZ();   // old
   yawAngle1 = mpu.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ(); 
   direct_degree = 1000;  //set direct_degree เป็นค่าเริ่มต้น  1000
   
  
  while(1)
    {
     // mpu6050.update();
      mpu.update();
      readport();
      yawAngle2 = mpu.getAngleZ();
      direct_degree = 1000 + (yawAngle2 - yawAngle1);

       Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );  
      // Serial.println(left_wheel_pulse_count);
      if(( direct_degree >= 999  ) && ( direct_degree <= 1001  ) )  {runfd(50, 51); }
      //else if( direct_degree <= 1002  ) {runfd(50, 51);  } 
      else if( direct_degree > 1001 ) {runfd(65, 0);  }   // runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเบนซ้าย
      else if( direct_degree < 999  ) {runfd(0, 65); }  //runfd(50, 65); //direct_degree มากกว่า 1000  หุ่นเบนขวา
     
      else if(left_wheel_pulse_count || right_wheel_pulse_count > wheel_pulse)  { ao(); ao();  break;} 
      
      /* 
      else if (port1 < ref1 && port2 < ref2)  {
            // หยุดและออกจากลูป
            runfd(0, 0);  
            ikb.motor(1, 2, 58); ikb.motor(2, 2, 51);   // หยุดลุย    runfd(-60,-51);  
            delay(50);      // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        */
        
       // else if (left_wheel_pulse_count || right_wheel_pulse_count > wheel_pulse)  { ao(); ao();  break;}
    
    } //end while

    ao();
      
}  //end void


/////////////////////////////////////////////////////////////////////////////////

void testcompass()   //  ทดสอบการทำงานของเข็มทิศ หมุนขวาค่าลด  หมุนซ้าย ค่าเพิ่ม
{
    mpu.update();
    ao();
   left_wheel_pulse_count = 0;  
   right_wheel_pulse_count = 0; 
   
   //yawAngle1 = mpu6050.getAngleZ();   // old
   yawAngle1 = mpu.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ(); 
   direct_degree = 500;  //set direct_degree เป็นค่าเริ่มต้น  1000
   
   
     while(0.5)
     {
       mpu.update();
      readport();
      yawAngle2 = mpu.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);
  
          
          Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );  
          matrix.setTextSize(1);
          matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
          matrix.setTextColor(LED_ON);
          matrix.setRotation(1);
           
           if (sw1() == 0 || sw2() == 0) 
          
             { break;           }  // ออกจาก loop ถ้ามีการกดสวิตช์     
                 
                 //Serial.println(direct_degree);
               //  Serial.println("Z Angle: " +String(direct_degree));
    matrix.clear();
    matrix.setCursor(0,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
    matrix.print(direct_degree);           // ข้อความที่ต้องการให้แสดง
    matrix.writeDisplay();
                 
     }  //end while
       matrix.setRotation(0);
    
  }  //end void

///////////////////////////////////////////////////////////////////////////////////
void turncompass_RR(float targetAngle)   //  void turncompass_RR(int turndegree)  
{
    ao(); ao();
   calibrateYaw();
   left_wheel_pulse_count = 0;  
   right_wheel_pulse_count = 0; 

    ////////////////////////for test new compass ///////////////////

  mpu.update();
  float initialAngle = mpu.getAngleZ();
  float currentTurned = 0;

  while (abs(currentTurned) < abs(targetAngle)) {
    mpu.update();
    currentTurned = mpu.getAngleZ() - initialAngle;

    float error = abs(targetAngle) - abs(currentTurned);
    int speed = 65; // ความเร็วเริ่มต้น

    // ขั้นบันไดลดความเร็ว เพื่อลดแรงเฉื่อย
    //if (error < 30) speed = 30; 
    if (error < 20) speed = 25; 

    if (targetAngle > 0) {
          ikb.motor(1, 1, speed);   ikb.motor(2, 2, speed); 
         // move(-speed, speed); // เลี้ยวซ้าย
    }
    else   {
          ikb.motor(1, 2, speed);   ikb.motor(2, 1, speed); 
          //move(speed, -speed);            // เลี้ยวขวา
          }
  } //end while

   ///////////////////////////////////////////////////////////////// 

   

   /*
   //yawAngle1 = mpu6050.getAngleZ();   // old
   yawAngle1 = mpu.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ(); 
   direct_degree = 500;  //set direct_degree เป็นค่าเริ่มต้น   500
   
   
     while(1)
     {
     mpu.update();
      readport();
      yawAngle2 = mpu.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1)*-1;    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
  
          
         // Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );  
          matrix.setTextSize(1);
          matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
          matrix.setTextColor(LED_ON);
          matrix.setRotation(1);
           
           //if (sw1() == 0 || sw2() == 0)  { break;  }  // ออกจาก loop ถ้ามีการกดสวิตช์   //  if (sw1() == 0 || sw2() == 0) 
           if ( direct_degree < turndegree )  {  ikb.motor(1, 1, 60);  ikb.motor(2, 2, 60);    }   
           else if ( direct_degree >= turndegree )  {  ao(); break;  }      //410,   391
                 
                 //Serial.println(direct_degree);
               //  Serial.println("Z Angle: " +String(direct_degree));
    matrix.clear();
    matrix.setCursor(0,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
    matrix.print(direct_degree);           // ข้อความที่ต้องการให้วิ่ง
    matrix.writeDisplay();
                 
     }  //end while
      
      ao();
       matrix.setRotation(0);
    */

    
     ao(); 
  }  //end void

////////////////////////////////////////////////////////////

void turncompass_LL( float targetAngle )   //   Ok  good   เลี้ยวซ้าย โดยใช้เข็มทิศ  แบบขั้นตอนเดียว
{
    ao(); ao();
   calibrateYaw();
   mpu.update();
   left_wheel_pulse_count = 0;  
   right_wheel_pulse_count = 0; 

    ////////////////////////for test new compass ///////////////////

  float startAngle = mpu.getAngleZ(); // เก็บค่ามุมเริ่มต้นก่อนเลี้ยว
  float currentAngle = 0;

  // วนลูปจนกว่าจะได้มุมที่ต้องการ
  while (abs(currentAngle) < abs(targetAngle)) 
  {
    mpu.update();
    currentAngle = mpu.getAngleZ()  -  startAngle;

    // คำนวณความแตกต่างของมุม
    float error = abs(targetAngle) - abs(currentAngle);
    
    // ปรับความเร็วแบบ Proportional (ยิ่งใกล้เป้าหมายยิ่งช้าลง)
    int speed = 60; // ความเร็วพื้นฐาน
    if (error < 20) speed = 25; // ลดความเร็วเมื่อใกล้ถึงเพื่อความแม่นยำ

    if (targetAngle > 0) {
            // เลี้ยวซ้าย    
           ikb.motor(1, 2, speed);  ikb.motor(2, 1, speed);  
           // move(-speed, speed);
          } 
    else {
                // เลี้ยวขวาคืน /เบรก
           ikb.motor(1, 1, speed);  ikb.motor(2, 2, speed);  
            //move(speed, -speed);
          }
    
  } //end while
      
      ao();  
     //  matrix.setRotation(0);
    
  }  //end void


////////////////////////////////////////////////////////////////////////////////////

void turn_RR_compass(int turn_degree)   //   เลี้ยว ขวา โดยใช้เข็มทิศ แบบละเอียด 2 ขั้นตอน
{                                       //turn_degree  = ค่ามุมที่ต้องการเลี้ยว
    const int INITIAL_SPEED = 50;       //50  95
    const int FINE_TUNE_SPEED = 35;     //35  50
    const float COARSE_TOLERANCE = 4.0;   //const float COARSE_TOLERANCE = 5.0; มุมเผื่อค่าผิดพลาดอย่างหยาบ
    const float FINE_TOLERANCE = 1.0;
    const int BASE_ANGLE = 500;
    
    ao(); // หยุดมอเตอร์ก่อนเริ่มการเลี้ยว
    delay(100); // รอให้หุ่นยนต์หยุดนิ่งสนิท
    
    mpu.update();
    float yawAngle1 = mpu.getAngleZ();  //เก็บค่ามุมก่อนหมุน
    float targetAngle = turn_degree;
    
    // ฟังก์ชันคำนวณความต่างของมุม
    auto getDeltaAngle = [&]() {
        mpu.update();
        float currentAngle = mpu.getAngleZ();     //อัพเดทค่ามุมปัจจุบัน
        return BASE_ANGLE + (currentAngle - yawAngle1);
    };

    // Phase 1: การเลี้ยวหยาบ
    while(true) {
        float currentDelta = getDeltaAngle();
        
        matrix.clear();
        matrix.setRotation(1);
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setCursor(0,0);
        matrix.print(currentDelta);
        matrix.writeDisplay();
        
        if(currentDelta > (targetAngle + COARSE_TOLERANCE)) {
            ikb.motor(1, 1, INITIAL_SPEED);
            ikb.motor(2, 2, INITIAL_SPEED);
        } else {
            ao();
            break;
        }
        
        readport(); // อ่านค่าพอร์ตต่างๆ
    }
    
    delay(100); // รอให้หุ่นยนต์หยุดนิ่ง

    // Phase 2: การปรับละเอียด
    int stabilityCounter = 0;
    const int STABILITY_THRESHOLD = 10;
    
    matrix.setRotation(0);
    while(stabilityCounter < STABILITY_THRESHOLD) {
        float currentDelta = getDeltaAngle();
        
        if(currentDelta > (targetAngle + FINE_TOLERANCE)) {
            ikb.motor(1, 1, FINE_TUNE_SPEED);
            ikb.motor(2, 2, FINE_TUNE_SPEED);
            stabilityCounter = 0;
        }
        else if(currentDelta < (targetAngle - FINE_TOLERANCE)) {
            ikb.motor(1, 2, FINE_TUNE_SPEED);
            ikb.motor(2, 1, FINE_TUNE_SPEED);
            stabilityCounter = 0;
        }
        else {
            stabilityCounter++;
            ao();
        }
        
        readport();
    }
    
    ao(); // หยุดมอเตอร์เมื่อเสร็จสิ้น

 /*   
    /////////////////////OLD CODE โค้ดเดิม/////////////////////
    ao();
     mpu6050.update();      
    left_wheel_pulse_count = 0;  
    right_wheel_pulse_count = 0; 
   
   yawAngle1 = mpu6050.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ(); 
   direct_degree = 500;  //set direct_degree เป็นค่าเริ่มต้น  1000
  
   
   
     while(1)
     {
      mpu6050.update();
      readport();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
  
          
         // Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );  
          matrix.setTextSize(1);
          matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
          matrix.setTextColor(LED_ON);
          matrix.setRotation(1);
           
           //if (sw1() == 0 || sw2() == 0)  { break;  }  // ออกจาก loop ถ้ามีการกดสวิตช์   //  if (sw1() == 0 || sw2() == 0) 
           if ( direct_degree > (turn_degree + 6) )  {  ikb.motor(1, 1, 50);  ikb.motor(2, 2, 50);    }   
           else if ( direct_degree <= (turn_degree + 6) )  {  ao(); break;  }      //410,   391
                 
                 //Serial.println(direct_degree);
               //  Serial.println("Z Angle: " +String(direct_degree));
    matrix.clear();
    matrix.setCursor(0,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
    matrix.print(direct_degree);           // ข้อความที่ต้องการให้วิ่ง
    matrix.writeDisplay();
                 
     }  //end while
      
      ao();
       matrix.setRotation(0);

        while(1)    // while 2 //
     {
      mpu6050.update();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
      readport();

            if ( direct_degree > (turn_degree + 1) )  {  ikb.motor(1, 1, 45);  ikb.motor(2, 2, 45);    }   
            else if ( direct_degree < (turn_degree - 1))  {  ikb.motor(1, 2, 45);  ikb.motor(2, 1, 45);    }   
            else if ( direct_degree == turn_degree )  {  ao(); break;  } 

     }  //end while 2
       
    ao();
    
    */  
  }  //end void

///////////////////////////////////////////////////////////////////////////////////  


void turn_LL_compass(int turn_degree)   //  เลี้ยว ซ้าย โดยใช้เข็มทิศ
{
  ao();

    const int INITIAL_SPEED = 50;       //50  95
    const int FINE_TUNE_SPEED = 35;     //35  50
    const float COARSE_TOLERANCE = 4.0;   //const float COARSE_TOLERANCE = 5.0; มุมเผื่อค่าผิดพลาดอย่างหยาบ
    const float FINE_TOLERANCE = 1.0; 
    const int BASE_ANGLE = 500;
    
    ao(); // หยุดมอเตอร์ก่อนเริ่มการเลี้ยว
    delay(100); // รอให้หุ่นยนต์หยุดนิ่งสนิท
    
    mpu.update();
    float yawAngle1 = mpu.getAngleZ();  //เก็บค่ามุมก่อนหมุน
    float targetAngle = turn_degree;
    
    // ฟังก์ชันคำนวณความต่างของมุม
    auto getDeltaAngle = [&]() {
        mpu.update();
        float currentAngle = mpu.getAngleZ();     //อัพเดทค่ามุมปัจจุบัน
        return BASE_ANGLE + (currentAngle - yawAngle1);
    };

    // Phase 1: การเลี้ยวหยาบ
    while(true) {
        float currentDelta = getDeltaAngle();
        
        matrix.clear();
        matrix.setRotation(1);
        matrix.setTextSize(1);
        matrix.setTextWrap(false);
        matrix.setTextColor(LED_ON);
        matrix.setCursor(0,0);
        matrix.print(currentDelta);
        matrix.writeDisplay();
        
        if(currentDelta < (targetAngle - COARSE_TOLERANCE)) {   //if(currentDelta > (targetAngle + COARSE_TOLERANCE)) {
            ikb.motor(1, 2, 50);     //  ikb.motor(1, 1, INITIAL_SPEED);
            ikb.motor(2, 1, 50);     //  ikb.motor(2, 2, INITIAL_SPEED);
        } else {
            ao();
            break;
        }
        
        readport(); // อ่านค่าพอร์ตต่างๆ
    }
    
    delay(100); // รอให้หุ่นยนต์หยุดนิ่ง
    
    /*
    // Phase 2: การปรับละเอียด
    int stabilityCounter = 0;
    const int STABILITY_THRESHOLD = 10;
    
    matrix.setRotation(0);
    while(stabilityCounter < STABILITY_THRESHOLD) {
        float currentDelta = getDeltaAngle();
        
        if(currentDelta > (targetAngle + FINE_TOLERANCE)) {
            ikb.motor(1, 1, FINE_TUNE_SPEED);
            ikb.motor(2, 2, FINE_TUNE_SPEED);
            stabilityCounter = 0;
        }
        else if(currentDelta < (targetAngle - FINE_TOLERANCE)) {
            ikb.motor(1, 2, FINE_TUNE_SPEED);
            ikb.motor(2, 1, FINE_TUNE_SPEED);
            stabilityCounter = 0;
        }
        else {
            stabilityCounter++;
            ao();
        }
        
        readport();
    }
    
    ao(); // หยุดมอเตอร์เมื่อเสร็จสิ้น
    */
///////////////////////////////////OLD program  โปรแกรมเดิม  ///////////////////////////////////////////
  /*
     mpu6050.update();      
    left_wheel_pulse_count = 0;  
    right_wheel_pulse_count = 0; 
   
   yawAngle1 = mpu6050.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ(); 
   direct_degree = 500;  //set direct_degree เป็นค่าเริ่มต้น  1000
  
   
   
     while(1)
     {
      mpu6050.update();
      readport();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
  
          
         // Serial.println("Z Angle: " +String(yawAngle1) +"  " + "Direct Angle: " +String(direct_degree)+" " +"pulse = "+String(left_wheel_pulse_count) );  
          matrix.setTextSize(1);
          matrix.setTextWrap(false);  // we dont want text to wrap so it scrolls nicely
          matrix.setTextColor(LED_ON);
          matrix.setRotation(1);
           
           //if (sw1() == 0 || sw2() == 0)  { break;  }  // ออกจาก loop ถ้ามีการกดสวิตช์   //  if (sw1() == 0 || sw2() == 0) 
           if ( direct_degree > (turn_degree - 6) )  {  ikb.motor(1, 2, 50);  ikb.motor(2, 1, 50);    }   
           else if ( direct_degree <= (turn_degree - 6) )  {  ao(); break;  }      //410,   391
                 
                 //Serial.println(direct_degree);
               //  Serial.println("Z Angle: " +String(direct_degree));
    matrix.clear();
    matrix.setCursor(0,0);        // matrix.setCursor(0,0); ==> ไม่วิ่ง
    matrix.print(direct_degree);           // ข้อความที่ต้องการให้วิ่ง
    matrix.writeDisplay();
                 
     }  //end while
      
      ao();
       matrix.setRotation(0);

        while(1)    // while 2 //
     {
      mpu6050.update();
      yawAngle2 = mpu6050.getAngleZ();
      direct_degree = 500 + (yawAngle2 - yawAngle1);    //หมุนขวา ค่ามุม ลดลง  หมุนซ้าย ค่ามุมเพิ่ม
      readport();

            if ( direct_degree > (turn_degree + 1) )  {  ikb.motor(1, 1, 45);  ikb.motor(2, 2, 45);    }   
            else if ( direct_degree < (turn_degree - 1))  {  ikb.motor(1, 2, 45);  ikb.motor(2, 1, 45);    }   
            else if ( direct_degree == turn_degree )  {  ao(); break;  } 

     }  //end while 2

     */
       
    ao();
    
  }  //end void

///////////////////////////////////////////////////////////////////////////////////  
