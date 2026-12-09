#include <iKB-1.h>
#include <Wire.h>
#include<SPI.h>
//#include <Servo.h> // ผนวกไลบรารี่
//#include <MPU6050_tockn.h>    // ผนวกไลบรารี่เข็มทิศ
#include <MPU6050_light.h>     // ผนวกไลบรารี่เข็มทิศ
MPU6050 mpu(Wire);            //compass

#include "openkb_switch_sw1_or_gpio23.h"
#include <Adafruit_GFX.h>
#include "Adafruit_LEDBackpack.h"
Adafruit_8x16minimatrix matrix = Adafruit_8x16minimatrix();

///////  ตัวแปร สวิตช์ sw3  /////////////////////////////////////
#define _sw3 23
#define BUTTON_PIN3 23   // switch 3 
////////////switch sw3 =====================================

// =========================
// CONFIG
// =========================
const int  BUTTON_PIN23 = 23;        //buttonPin
const unsigned long debounceDelay = 30;  // ms
bool triggerFlag = false;
// =========================
// VARIABLES
// =========================
bool buttonState = HIGH;        // สถานะนิ่งของปุ่ม
bool lastButtonState = HIGH;    // สถานะรอบก่อน
unsigned long lastDebounceTime = 0;


////////////////////////sound buzzer///////////////////////////////
//#include <Tone32.h>
//#define BUZZER_PIN 13  //กำหนดขาของลำโพง buzzer ที่ต่ออยู่
//#define BUZZER_CHANNEL 0

/////////////////////////////////////////////////////////////////////

  unsigned long last1=0;

////////////////////////compass////////////////////////

//MPU6050 mpu6050(Wire);  //compass
  int yawAngle1 = 0;     //float yawAngle = 0;
  int yawAngle2 = 0;     //float yawAngle = 0;
  int direct_degree = 0;
  int menunumber = 0;
  int currentnumber = 0;
  int lastnumber  = 0;
  int shownumber = 0;
  

////////////Encoder//////////////
#define ENC_IN_RIGHT_A 18    //34  //18
#define ENC_IN_LEFT_A 19     // 35  //19

volatile long right_wheel_pulse_count = 0;    //เก็บค่าการหมุนของล้อ
volatile long left_wheel_pulse_count = 0;

////////////////////////////////////////////////////////////////////////////
 // ประกาศตัวแปรสำหรับจัดการเวลา
 unsigned long last_time = 0;
 unsigned long previousTime = millis();

int menu =1;
// ประกาศตัวแปรสำหรับจัดการเวลา การแสดงผลทาง dot matrix
unsigned long previousMillis = 0;     // เก็บค่าเวลาเริ่มต้น
const long SCROLL_DELAY = 30;         //ระยะเวลาที่ต้องการ (เดิมใช้ delay 30)
int8_t xPos = 7;                      // ตำแหน่งเริ่มต้นของข้อความ
bool needsUpdate = true;              //เพื่อควบคุมการอัพเดทเฉพาะเมื่อถึงเวลา

/////////////////port light sensor//////////////
int port1=0;
int port2=1;
int port3=2;
int port4=3;

//int port5=4;

////////////////ค่าอ้างอิงที่ใช้แทรกเส้นของแต่ละพอร์ต//////////////////////
int ref1=600;   //ref1=589;
int ref2=600;  //ref2=553;
int ref3=2700;
int ref4=2700;

int ref5 = 500;

///////////////////////////////เชื่อมมต่อ บอร์ด ikb1  ///////////////////////////////
iKB_1 ikb(&Wire1);

////////////////////////////////////////////////////////////////////////////////////////// 
  
 /////////////stop all motor 200 ms  ////////////
void ao()
 {
  ikb.motor(1, 1, 0); ikb.motor(2, 1, 0);
  delay(50); 
 }
  
/////////////switch  sw3 ////////////////////////
//int sw3(){    //  // switch 3
//  pinMode(_sw3,INPUT_PULLUP);
//  return digitalRead(_sw2);
//}

//////////////////==============================

void setup() {

  Serial.begin(115200);
    Wire.begin(); 
    Wire1.begin(4, 5);   /////เชื่อมมต่อ บอร์ด ikb1    
     ikb.begin();        /////เชื่อมมต่อ บอร์ด ikb1
   //pinMode(BUTTON_PIN23, INPUT_PULLUP);
   pinMode(_sw3, INPUT_PULLUP);
 
////////////////////Compass///////////////////     
       ////Old Compass //// เข็มทิศเดิม
 /* mpu6050.begin();      ///compass start
  mpu6050.calcGyroOffsets(true);
  yawAngle1 = mpu6050.getAngleZ();
  //yawAngle1 = 0;

  */

/////////เข็มทิศใหม่//////////
    
  byte status = mpu.begin();
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  while(status!=0){ } // stop everything if could not connect to MPU6050
  
  Serial.println(F("Calculating offsets, do not move MPU6050"));
  delay(1000);
  mpu.calcOffsets(true,true); // gyro and accelero
  Serial.println("Done!\n");
  direct_degree = 1000;
  delay(220);
  calibrateYaw();
/////////////////////show  text massage////////////////////////////////////////////
 matrix.begin(0x70);  // pass in the address   
 msg_count();
 msg1();       
 ao();


  ////////////////////Encoder//////////////////////////////////////
  
    // Set pin states of the encoder
  pinMode(ENC_IN_RIGHT_A , INPUT_PULLUP);
  pinMode(ENC_IN_LEFT_A , INPUT_PULLUP);
  // Every time the pin goes high, this is a pulse
  attachInterrupt(digitalPinToInterrupt(ENC_IN_RIGHT_A), right_wheel_pulse, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_IN_LEFT_A), left_wheel_pulse, RISING);

//////////////////////////////////////////////////////////////////////////////////
    

    openkb_ok();  //รอกดสวิตช์ sw1 ก่อนจึงจะเริ่มทำงาน
    ao();
   
///////////////////For Test Program/////////////////////
   //linestop();
   //runcompass(3500);  //delay(1200);  no work no stop
   

}  //end setup

void loop() {
  //sw1();
  //sw2();
  //sw3();
 
  //bool s3Pressed = sw3();
  
 //menu_encoder();
 delay(20);
 //int menu = map(menunumber,0,10,0,10);
 int nob = analogRead(25); 
 int menu = map(nob,0,4095,0,10);
   
            Item(); // แสดงผลรายละเอียดแต่ละเมนู
         //   OLED.display(); 
          //  delay(80);
  
          Serial.print("menu : ");
          Serial.println(menu);
          
          if ((sw1() == 0)and(menu==0)) {  msg_MENU();    }
          if  ((sw1() == 0) and (menu==1))  {for (int x=1; x>=1; x++)  {  readport_matrix(); }} //ทำงานตามเมนูที่ 1  // { readlightsensor();}}
          if  ((sw1() == 0 || sw2() == 0)  and (menu==2))   {for (int y=1; y<=1; y++) { color_green();   } }          //ทำงานตามเมนูที่ 2  //{track_line();}   
          if  ((sw1() == 0 || sw2() == 0) and(menu==3))     {for (int y=1; y<=1; y++) { Line_L_backstop();  }}
          if  ((sw1() == 0 || sw2() == 0) and(menu==4)) {for (int x=1; x<=1; x++)     { program4();       }}  //ทำงานตามเมนูที่ 4 จำนวน 1 รอบ
          if  ((sw1() == 0 || sw2() == 0) and(menu==5)) {for (int x=1; x<=1; x++)     {  turncompass_RR(70);    }}   //ถ้า x>= 1 จะทำงานไม่รู้จบ
          if  ((sw1() == 0 || sw2() == 0) and(menu==6)) {for (int x=1; x<=1; x++)     {  black_stop();    }}   //ถ้า x<= 1 จะทำงานเพียง  1  รอบ
          if  ((sw1() == 0 || sw2() == 0) and(menu==7)) {for (int x=1; x<=1; x++)     {   testcompass();  }}
          if  ((sw1() == 0 || sw2() == 0) and(menu==8)) {for (int x=1; x<=1; x++)     { Line_R_backstop();          }}
          if  ((sw1() == 0) &&  menu==9 )    { turncompass_LL(70);  }     //640 ล้อยาง,  616
          //if  ((sw1() == 0 || (sw3() == 1) ) and(menu==9))   /*{for (int x=1; x<=1; x++)  */   { triggerFlag = false;  turncompass_LL(70);   } 
          if  ((sw1() == 0 || sw2() == 0) and(menu==10)) {for (int x=1; x<=1; x++)    { program5();   } }  //323  ล้อยาง   //
         
         // OLED.clearDisplay();  testcompass();

}  //end loop

//////////////////////////////////////////////////////////////////////
////////////////////////////////////แสดงผลรายละเอียดแต่ละเมนู///// //////////////////////////////////////////////////////

void Item() {      // 

      // int nob = analogRead(25);        //ตัวหมุนปรับค่า(knop) ต่อที่พอร์ต 25
     //menu_encoder();
                  
       //int menu = map(menunumber,0,10,0,10); //แปลงค่า  0- 4095 เป็น 0-12 หรือ มีเมนู 12 เมนู
       //while(menu==0){OLED.setCursor(0,15); OLED.println(" "); break;}
       int nob = analogRead(25);       
       int menu = map(nob,0,4095,0,10); 
       if(menu==0){ msg_MENU();   }
       else if(menu==1)   {msg111();  }
       else if (menu==2)  {msg222();  }
       else if(menu==3)   {msg333();  }
       else if(menu==4)   {msg444();  }
       else if(menu==5)   {msg555();  }
       else if(menu==6)   {msg666();  }
       else if(menu==7)   {msg777();  }
       else if(menu==8)   {msg888();  }
       else if(menu==9)   {msg999();  }
       else if(menu==10)  {msg10();   }
      
    // delay(100); 
  }    ///end Item Function
//////////////////สิ้นสุดส่วนแสดงผลรายละเอียดแต่ละเมนู/////////////



//////////////////////////////////////////////////////////////////////////////////////////
void readport() {
      port1 = ikb.analogRead(0);   // เดิม  1
      port2 = ikb.analogRead(1);
      port3 = analogRead(32);
      port4 = analogRead(33);
  }

//////////////////////////Encoder Wheel /////////////////////////////////
void right_wheel_pulse() {
  right_wheel_pulse_count++;

  
}


void left_wheel_pulse() {
  left_wheel_pulse_count++;

  
}
////////////////////////////////////////////////
void linestop() {     // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
       readport();  // อ่านค่าจากพอร์ต 
      mpu.update();
  left_wheel_pulse_count = 0;  
  right_wheel_pulse_count = 0; 
   
   yawAngle1 = mpu.getAngleZ();
   //yawAngle = yawAngle - yawAngle;
   yawAngle2 = 0;  //yawAngle = mpu6050.getAngleZ(); 
   direct_degree = 1000;  //set direct_degree เป็นค่าเริ่มต้น  1000
        

   do{
       readport();  // อ่านค่าจากพอร์ต 
      mpu.update();
      readport();
      yawAngle2 = mpu.getAngleZ();
      direct_degree = 1000 + (yawAngle2 - yawAngle1);
  
            //runfd(50,51); //delay(2); 
      if(( direct_degree >= 999  ) && ( direct_degree <= 1001  ) )  {runfd(25,25 ); }    //  runfd(60,61 ); runfd(40,41 );
      //else if( direct_degree <= 1002  ) {runfd(50, 51);  } 
      else if( direct_degree > 1001 ) {runfd(35, 25);  }   // runfd(65, 51);    //direct_degree มากกว่า 1000  หุ่นเบนซ้าย
      else if( direct_degree < 999  ) {runfd(25, 35); }  //runfd(50, 65); //direct_degree มากกว่า 1000  หุ่นเบนขวา
       
     // Serial.print("Pulse1:");
     // Serial.println(left_wheel_pulse_count);
     }
      while(port1 >= ref1 && port2 >= ref2  );  //     ( port1 > ref1 && port2 > ref2 ) 

      ikb.motor(1, 2, 30); ikb.motor(2, 2, 30);   // หยุดลุย    runfd(-60,-51);  
            delay(100);      // รอเวลาเพื่อรับคำสั่งถัดไป 
   
       goback_encoder(50);   // ถอย หมุนครึ่งรอบล้อ  //45   goback_encoder(75); 
     
    // หยุดการทำงานหลังจากออกจากลูป
    

     ao();
  
      
}  //end linestop

///////////////////////////////////////////////////////////////////////////////

void testtime(int time_act) 
{
    unsigned long last1 = millis();  // เก็บค่าเวลา millis() ล่าสุดไว้ในตัวแปร last1

    while (1) {
        unsigned long currentMillis = millis();  // เก็บค่า millis() ปัจจุบันไว้ในตัวแปร currentMillis

        if (currentMillis - last1 >= time_act) {
            last1 = currentMillis;  // ปรับค่า last1 เป็นค่า currentMillis เพื่อบันทึกเวลาล่าสุดที่ทำงาน

            runfd(0, 0);  // หยุดการเคลื่อนที่หุ่นยนต์

            Serial.print("Time elapsed: ");
            Serial.print(time_act);
            Serial.println(" ms");

            break;  // ออกจากลูป while
        } 
        else {
            linestop();  // เรียกใช้ฟังก์ชัน linestop() หยุดการทำงานของหุ่นยนต์เมื่อเจอเส้นดำ
        }
    }

    ao();  // หยุดการทำงานของอุปกรณ์
}


void runfd(int motor1,int motor2)  ///วิ่งตามเส้น วิ่งตรง ตามกำหนดความเร็วของแต่ละมอเตอร์
{
   int speeda  =  motor1;
   int speedb  = motor2;
     if(speeda < 0) {ikb.motor(1, 2, abs(speeda));     // ถ้าความเร็วมอเตอร์น้อยกว่า 0 ให้หมุนกลับหลัง                   
                     ikb.motor(2, 1, speedb);          //  มอเตอร์ซ้ายหมุนค่อนข้างช้า
                  
                    } 
     if(speedb < 0) {ikb.motor(2, 2, abs(speedb));
                     ikb.motor(1, 1, speeda);
                     
                     }
                 

      else{
           ikb.motor(1, 1, speeda); //delay(1); 
          // ikb.motor(1, 1, speeda); //delay(1); 
          //ikb.motor(1, 1, speeda); //delay(1);   
           ikb.motor(2, 1, speedb); //delay(1);  //  มอเตอร์ซ้ายหมุนค่อนข้างช้า
           
          }
}

/////////////////////////////////
void LL()       //เลี้ยวซ้าย   90 องศา
 {
 
      ao(); 
  ikb.motor(1, 2, 50);
  ikb.motor(2, 1, 51);
  delay(250); //(210)
    ao(); 
 
 }    
//////////////////////////////////

void LL_bigfoot()       //เลี้ยวซ้าย   90 องศา
 {
 
      ao(); 
  ikb.motor(1, 2, 100);
  ikb.motor(2, 1, 100);
  delay(500); //(210)
    ao(); 
 
 }  
    
void RR()       //เลี้ยวซ้าย   90 องศา
 {
 
      ao(); 
  ikb.motor(1, 1, 50);
  ikb.motor(2, 2, 51);
  delay(295);//270
    ao(); 

 }    
//////////////////////////////////

void black_stop()      /////วิ่งถอยหลัง เจอเส้นดำจะหยุด และตั้งลำ
{
    ao(); 
        while(1)    
                      { readport();  
                            if( (port3>ref3)&&(port4>ref4))  
                              { ikb.motor (1, 2, 26); ikb.motor (2, 2, 30);  }   // ถอยตรง 
                              
                           else if( (port3 < ref3)  && (port4 < ref4))                  //เจอ ดำๆ  หยุด         
                           { ikb.motor (1, 1, 0); ikb.motor (2, 1, 0); delay(10);
                           ikb.motor(1, 1, 40); ikb.motor(2, 1, 41 );  delay(50);
                           ao(); break; }                
                                                                                           
                              else  if( (port3 < ref3)||(port4 < ref4) )  
                                     { ikb.motor (1, 1, 0); ikb.motor (2, 1, 0);
                                        ikb.motor(1, 1, 40); ikb.motor(2, 1, 41 );  delay(200);  
                                      ao(); 
                                          while(1)    //ตั้งลำ
                                          
                                                  { readport(); 
                                                    if( (port3 > ref3)  &&  (port4 > ref4)  )     ///ถ้าหลังเจอขวาๆ  ถอยหลัง
                                                        {   ikb.motor(1, 2, 20);   ikb.motor(2, 2, 20 );   } 
                                                        
                                                    else if( (port3 < ref3)  &&  (port4 > ref4)  )     ///ถ้าหลังซ้ายเจอดำ  ล้อขวาถอยหลัง
                                                        {   ikb.motor(1, 1, 10);   ikb.motor(2, 2, 20 );   } 
                                                      
                                                     else  if( (port3 > ref3)  &&  (port4 < ref4)  )     ///ถ้าหลังขวาเจอดำก่อน  ล้อซ้ายถอยหล้ง
                                                        {    ikb.motor(1, 2, 30); ikb.motor(2, 1, 10);   } 
                                                   
                                                    else    if( (port3 < ref3)  && (port4 < ref4))                                                    
                                                           { ikb.motor (1, 1, 0); ikb.motor (2, 1, 0); ao();  break; } 
                                                        
                                                  }  // end while //ตั้งลำ
                                      
                                      } //end ในตั้งลำตั้งลำ                             
                      }  // end while  นอกสุด
          //ikb.motor(1, 1, 41 );  delay(60);    //ปรับให้ตั้งฉากตรงมากขึ้น
          ao(); 

}  // end void black_stop

//////////////////////  ==  sw3    =//////////////
// ตัวอย่าง state ที่ถูกสั่งด้วยปุ่ม


// =========================
// SETUP
// =========================
/*
void setup() {
  Serial.begin(115200);
  pinMode(buttonPin, INPUT_PULLUP);

  Serial.println("Short-Press Button System Ready (GPIO23)");
}
   */
// =========================
// LOOP
// =========================
    /*
void loop() {
  handleShortPress();

  // ตัวอย่าง: ทำงานเมื่อมีการกดปุ่มสั้น
  if (triggerFlag) {
    triggerFlag = false;   // เคลียร์แฟลกหลังใช้งาน

    runProgramOnce();
  }
}
      */
// =========================
// SHORT PRESS HANDLER
// =========================
bool sw3() {
  bool reading = digitalRead(BUTTON_PIN23);
  bool shortPressDetected = false;

  if (reading != lastButtonState) {
    lastDebounceTime = millis();
  }

  if ((millis() - lastDebounceTime) > debounceDelay) {
    if (reading != buttonState) {
      buttonState = reading;

      // HIGH → LOW = short press
      if (buttonState == LOW) {
        shortPressDetected = true;
      }
    }
  }

  lastButtonState = reading;
  return shortPressDetected;
}


// =========================
// ACTION ON SHORT PRESS
// =========================
void onShortPress() {
  Serial.println("Short Press Detected!");

  // ตั้งแฟลกเพื่อสั่งงานโปรแกรมอื่น
  triggerFlag = true;
}

// =========================
// EXAMPLE PROGRAM
// =========================
void runProgramOnce() {
  Serial.println("Running Program Once...");
  Serial.println(sw3());

  // ใส่คำสั่งจริงของคุณที่นี่
  // เช่น startRobot();
  // หรือ changeMode();

  delay(100); // กันสแปม log
}

//////////////////========สิ้นสุด ตัวอย่าง sw3 =============================

void switch3() {
 int buttonState = digitalRead(_sw3);
  // แสดงผลสถานะของปุ่มบน Serial Monitor
  Serial.println(buttonState);

}

void readport_matrix()
{
  while (1) {
    readport();

    // เมนู 1: กด SW1 บนบอร์ดหรือสวิตช์ GPIO23 ก็ได้
    while (sw1() == 0) {
      for (int x = 1; x <= 3; x++) {
        Serial.println("P1= " + String(port1) + "  " + "P2= " + String(port2) + "  " + "P3= " + String(port3) + "  ");
        msg2();
        delay(50);
      }
    }

    while (sw2() == 0) {
      for (int x = 1; x <= 3; x++) {
        Serial.println("P3= " + String(port3) + "  " + "P4= " + String(port4));
        msg3();
        delay(50);
      }
    }
  }
}

void turncompass_LL(float targetAngle)
{
  ao(); ao();
  calibrateYaw();
  mpu.update();
  left_wheel_pulse_count = 0;
  right_wheel_pulse_count = 0;

  float startAngle = mpu.getAngleZ();
  float currentAngle = 0;

  while (abs(currentAngle) < abs(targetAngle)) {
    mpu.update();
    currentAngle = mpu.getAngleZ() - startAngle;
    float error = abs(targetAngle) - abs(currentAngle);
    int speed = 60;
    if (error < 20) speed = 25;

    if (targetAngle > 0) {
      ikb.motor(1, 2, speed); ikb.motor(2, 1, speed);
    } else {
      ikb.motor(1, 1, speed); ikb.motor(2, 2, speed);
    }
  }
  ao();
}
