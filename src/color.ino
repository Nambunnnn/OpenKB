void black_Line(int action) {     // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
   ao();
   
    while (1) {
        readport();  // อ่านค่าจากพอร์ต (assumed function)

        // ตรวจสอบเงื่อนไขที่ใช้ในการติดตามเส้น
        if (port1 > ref1 && port2 > ref2) {
            runfd(45, 47); // วิ่งตรง
        
        
        } else if (port1 < ref1 && port2 < ref2)  {
            // หยุดและออกจากลูป
            ikb.motor(1, 1, 0); ikb.motor(2, 1, 0); 
            ikb.motor(1, 2, 60); ikb.motor(2, 2, 51);   // หยุดลุย    runfd(-60,-51);  
            delay(50);      // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        
    }  //end  while

      ao();
      if (action ==1) {
        // ไปข้างหน้า
        run_encoder2(100);
       } else if (action ==2) {
         // ถอยหลัง
         goback_encoder(100);
         } else if (action == 3) {
          // lEFT
          RR_encoder();
          } else if (action == 4) {
            // RIGHT
            LL_encoder();
            }
    // หยุดการทำงานหลังจากออกจากลูป
    
    delay(100);     // รอเวลาเพื่อรับคำสั่งถัดไป
      wang1();
      ao();
      
}  //end linestop

////////////////////////////////////////////////

////////////////////////////////////////////////
void color_green() {     // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
   ao();
   
    while (1) {
        readport();  // อ่านค่าจากพอร์ต (assumed function)

        // ตรวจสอบเงื่อนไขที่ใช้ในการติดตามเส้น
        if (port1 >= ref1 && port2 >= ref2) {
            runfd(30, 33);  // วิ่งตรง
        
        
        } else if (port1 < ref1 && port2 < ref2)  {
            // หยุดและออกจากลูป
            ikb.motor(1, 1, 0); ikb.motor(2, 1, 0); 
            ikb.motor(1, 2, 50); ikb.motor(2, 2, 40);   // หยุดลุย    runfd(-60,-51);  
            delay(50);      // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        
    }  //end  while

      ao();
      goback_encoder(140);   // ถอย หมุนครึ่งรอบล้อ
     
    // หยุดการทำงานหลังจากออกจากลูป
    
    delay(100);     // รอเวลาเพื่อรับคำสั่งถัดไป
      wang1();
      ao();
      
}  //end linestop

/////////////////////////////////////////////////////////////////////////////////////////////////

void color_red() {     // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
   ao();
    while (1) {
        readport();  // อ่านค่าจากพอร์ต (assumed function)

        // ตรวจสอบเงื่อนไขที่ใช้ในการติดตามเส้น
        if (port1 >= ref1 && port2 >= ref2) {
            runfd(30, 33);  // วิ่งตรง
        
        
        } else if (port1 < ref1 && port2 < ref2)  {
            // หยุดและออกจากลูป
            ikb.motor(1, 1, 0); ikb.motor(2, 1, 0); 
            ikb.motor(1, 2, 50); ikb.motor(2, 2, 40);   // หยุดลุย    runfd(-60,-51);  
            delay(50);      // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        
    }  //end  while  

      ao();
      goback_encoder( 130);   // ถอย หมุนครึ่งรอบล้อ
     
    // หยุดการทำงานหลังจากออกจากลูป
    
    delay(100);     // รอเวลาเพื่อรับคำสั่งถัดไป
     wang1();
      ao();
  
      
}  //end linestop

void color_yellow() {     // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า

   ao();
    while (1) {
        readport();  // อ่านค่าจากพอร์ต (assumed function)

        // ตรวจสอบเงื่อนไขที่ใช้ในการติดตามเส้น
        if (port1 >= ref1 && port2 >= ref2) {
            runfd(30, 30);  // วิ่งตรง
        
        
        } else if (port1 < ref1 && port2 < ref2)  {
            // หยุดและออกจากลูป
            ikb.motor(1, 1, 0); ikb.motor(2, 1, 0); 
            ikb.motor(1, 2, 50); ikb.motor(2, 2, 40);   // หยุดลุย    runfd(-60,-51);  
            delay(50);      // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        
    }  //end  while  

      ao();
      goback_encoder( 130);   // ถอย หมุนครึ่งรอบล้อ
     
    // หยุดการทำงานหลังจากออกจากลูป
    
    delay(100);     // รอเวลาเพื่อรับคำสั่งถัดไป
     wang1();
      ao();
  
      
}  //end linestop


void color_blue() {     // หยุดเมิ้อเจอเส้น ดำ ด้านหน้า
   ao();
    
    while (1) {
        readport();  // อ่านค่าจากพอร์ต (assumed function)

        // ตรวจสอบเงื่อนไขที่ใช้ในการติดตามเส้น
        if (port1 >= ref1 && port2 >= ref2) {
            runfd(35, 35);  // วิ่งตรง
        
        
        } else if (port1 < ref1 && port2 < ref2)  {
            // หยุดและออกจากลูป
            ao();
            ikb.motor(1, 1, 0); ikb.motor(2, 1, 0); 
            ikb.motor(1, 2, 60); ikb.motor(2, 2, 60);   // หยุดลุย    runfd(-60,-51);  
            delay(30);      // รอเวลาเพื่อรับคำสั่งถัดไป
            break;
        }
        
    }  //end  while  

      ao();

        /*      
        while(1)
            {  
                 readport();  //
              
          
              if (  (port1 < 320) && (port2 < 320)  ) {
                  runfd(38, 35);  }// วิ่งตรง
                  
              else   if ( (port1 >= 320) && (port2 >=320) ) {
                //ikb.motor(1, 1, 0); ikb.motor(2, 1, 0); 
                ikb.motor(1, 2, 50); ikb.motor(2, 2, 51);   // หยุดลุย    runfd(-60,-51);  
                delay(80);      // รอเวลาเพื่อรับคำสั่งถัดไป
                break;
              }
          
          }  //end  while  

      */
    
      goback_encoder( 20);   // ถอย หมุนครึ่งรอบล้อ
     
    // หยุดการทำงานหลังจากออกจากลูป
   
    //delay(100);     // รอเวลาเพื่อรับคำสั่งถัดไป
     wang1();
      ao();
  
      
}  //end linestop
