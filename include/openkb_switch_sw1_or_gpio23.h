#define _sw1 16
#define _sw2 14
#define BUTTON_PIN 16 


int sw1(){
  pinMode(_sw1,INPUT_PULLUP);
  pinMode(23,INPUT_PULLUP);
  return (digitalRead(_sw1) == LOW || digitalRead(23) == LOW) ? LOW : HIGH;
}
int SW1_legacy(){
  pinMode(_sw1,INPUT);
  return digitalRead(_sw1);
}
int sw1_ok(){
  pinMode(_sw1,INPUT);
  return digitalRead(_sw1);
}

int sw2(){
  pinMode(_sw2,INPUT_PULLUP);
  return digitalRead(_sw1);
}


void openkb_sw1(){
  while(sw1() == 1)   //old = 1
            {
                //set_oled(0,0,"press sw1 ");
               // set_oled(0,8,"to start ");
              }
              Serial.println("Presss sw1");
             // set_oled_clear();
  
  }

void openkb_ok(){

	pinMode(BUTTON_PIN ,INPUT_PULLUP);
  do
            {
                //currentState = digitalRead(BUTTON_PIN);
                Serial.println("Go..1");
                delay(50);
                //break;
              }
      
      while(sw1()==1 ); 
}
