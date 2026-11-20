/*
  Caterpillar rover motor ESP32 (ESP32-WROOM-32).
  Exact retained map: FL PWM5 DIR17, FR PWM16 DIR4, RL PWM18 DIR12, RR PWM21 DIR22.
  iBUS RX GPIO13. CH1=steering, CH2=throttle, CH5=mode, CH6=mechanism AUX, CH7=wheel test.

  CH5 policy (3-position switch, calibrate pulse widths before use):
    <= CH5_STOP_MAX : STOP
    middle band     : MANUAL (CH1/CH2 local RC)
    >= CH5_AUTO_MIN : AUTO (host commands, host watchdog required)
    missing/invalid receiver: FAILSAFE_STOP

  Host: HELLO,1 / PING,seq / DRIVE,seq,left,right / STOP,seq
  Telemetry: RC,mode,ch5,steer,throttle,rc_left,rc_right,ch6,ch7

  GPIO12 is a strapping pin on classic ESP32. A driver pulling it high during reset can
  prevent boot. Keep the mapping only if your driver input state is verified safe; consider
  relocating RL DIR after confirming the harness. Software cannot remove the strap risk.
*/
#include <Arduino.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#include <string.h>
#include <stdlib.h>

#define INTEGRATED_MECHANISM 0  // Set 1 only after servo pins and power are confirmed.
#if INTEGRATED_MECHANISM
#include <ESP32Servo.h>
#endif

static const int RX_IBUS=13;
static const int PWM_PIN[4]={5,16,18,21};       // FL,FR,RL,RR
static const int DIR_PIN[4]={17,4,12,22};      // FL,FR,RL,RR
static const bool INV[4]={false,false,false,false};
static const int CH_STEER=0, CH_THROTTLE=1, CH5=4, CH6=5, CH7=6;
static const int CH5_STOP_MAX=1300, CH5_AUTO_MIN=1700, RC_CENTER=1500, RC_DEADBAND=25;
static const uint32_t BAUD=115200, IBUS_TIMEOUT_MS=300, HOST_TIMEOUT_MS=350, TELEMETRY_MS=100;
static const uint32_t PWM_HZ=20000; static const uint8_t PWM_BITS=8;
static const int PWM_MAX=255;
static const int MOTOR_TEST_PWM=55; // wheels raised only; calibrate conservatively.
static const uint32_t MOTOR_TEST_MS=2000, MOTOR_TEST_GAP_MS=250;

uint8_t ibusFrame[32]; int ibusIndex=0; uint16_t channels[14]={0};
bool rcValid=false,hostSeen=false; uint32_t lastRC=0,lastHost=0,lastTelemetry=0;
int ch5Value=0,ch6Value=0,ch7Value=0,steerValue=0,throttleValue=0,rcLeft=0,rcRight=0,hostLeft=0,hostRight=0;
String inputLine; bool lastTestHigh=false; int testPhase=0,testMotor=0; uint32_t testTimer=0;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmBegin(){for(int i=0;i<4;i++){ledcAttach(PWM_PIN[i],PWM_HZ,PWM_BITS);ledcWrite(PWM_PIN[i],0);}}
void pwmOut(int i,int value){ledcWrite(PWM_PIN[i],value);}
#else
static const int PWM_CH[4]={0,1,2,3};
void pwmBegin(){for(int i=0;i<4;i++){ledcSetup(PWM_CH[i],PWM_HZ,PWM_BITS);ledcAttachPin(PWM_PIN[i],PWM_CH[i]);ledcWrite(PWM_CH[i],0);}}
void pwmOut(int i,int value){ledcWrite(PWM_CH[i],value);}
#endif

void oneMotor(int i,int value){value=constrain(value,-PWM_MAX,PWM_MAX);if(INV[i])value=-value;digitalWrite(DIR_PIN[i],value>0?HIGH:LOW);pwmOut(i,abs(value));}
void stopAll(){for(int i=0;i<4;i++){pwmOut(i,0);digitalWrite(DIR_PIN[i],LOW);}}
void driveSides(int left,int right){left=constrain(left,-255,255);right=constrain(right,-255,255);oneMotor(0,left);oneMotor(2,left);oneMotor(1,right);oneMotor(3,right);}
int channelCmd(uint16_t raw){int v=constrain((int)raw,1000,2000)-RC_CENTER;if(abs(v)<=RC_DEADBAND)return 0;v += v>0?-RC_DEADBAND:RC_DEADBAND;return constrain(map(v,-475,475,-255,255),-255,255);}
String rcMode(){if(!rcValid || millis()-lastRC>IBUS_TIMEOUT_MS)return "FAILSAFE_STOP";if(ch5Value<=CH5_STOP_MAX)return "STOP";if(ch5Value>=CH5_AUTO_MIN)return "AUTO";return "MANUAL";}

bool validIBUS(){if(ibusFrame[0]!=0x20||ibusFrame[1]!=0x40)return false;uint16_t sum=0xFFFF;for(int i=0;i<30;i++)sum-=ibusFrame[i];uint16_t rx=(uint16_t)ibusFrame[30]|((uint16_t)ibusFrame[31]<<8);return sum==rx;}
void acceptIBUS(){for(int i=0;i<14;i++)channels[i]=(uint16_t)ibusFrame[2+2*i]|((uint16_t)ibusFrame[3+2*i]<<8);for(int i=0;i<7;i++)if(channels[i]<750||channels[i]>2250)return;
  rcValid=true;lastRC=millis();ch5Value=channels[CH5];ch6Value=channels[CH6];ch7Value=channels[CH7];steerValue=channels[CH_STEER];throttleValue=channels[CH_THROTTLE];
  int s=channelCmd(channels[CH_STEER]),t=channelCmd(channels[CH_THROTTLE]);rcLeft=constrain(t+s,-255,255);rcRight=constrain(t-s,-255,255);
  int mx=max(abs(rcLeft),abs(rcRight));if(mx>255){rcLeft=rcLeft*255/mx;rcRight=rcRight*255/mx;}}
void readIBUS(){while(Serial2.available()){uint8_t b=(uint8_t)Serial2.read();if(ibusIndex==0){if(b==0x20)ibusFrame[ibusIndex++]=b;continue;}if(ibusIndex==1){if(b==0x40)ibusFrame[ibusIndex++]=b;else ibusIndex=(b==0x20)?1:0;continue;}ibusFrame[ibusIndex++]=b;if(ibusIndex==32){if(validIBUS())acceptIBUS();ibusIndex=0;}}
  if(rcValid && millis()-lastRC>IBUS_TIMEOUT_MS){rcValid=false;ch5Value=ch6Value=ch7Value=0;rcLeft=rcRight=0;}}

#if INTEGRATED_MECHANISM
static const bool MECH_ENABLED=false; // set true only after physical calibration
static const int ARM_PIN=25,DUMP_PIN=26; // provisional - confirm
static const int ARM_UP=35,ARM_DOWN=115,DUMP_STOW=20,DUMP_OPEN=120;
Servo armServo,dumpServo; bool servosAttached=false,servoBusy=false,servoDwelling=false;float armPos=ARM_UP,dumpPos=DUMP_STOW,servoPos=0;int servoTarget=0;Servo* activeServo=nullptr;
uint32_t servoSeq=0,servoLastStep=0,servoDwellUntil=0;int servoDwellMs=300;float servoSlew=30;String servoName;
void attachMechanism(){if(servosAttached)return;armServo.setPeriodHertz(50);dumpServo.setPeriodHertz(50);armServo.attach(ARM_PIN,500,2500);dumpServo.attach(DUMP_PIN,500,2500);armPos=ARM_UP;dumpPos=DUMP_STOW;armServo.write(ARM_UP);dumpServo.write(DUMP_STOW);servosAttached=true;}
void beginServo(uint32_t seq,String name,int target,float slew,int dwell){if(!MECH_ENABLED){Serial.printf("NACK,%lu,MECHANISM_DISABLED\n",(unsigned long)seq);return;}if(servoBusy){Serial.printf("NACK,%lu,BUSY\n",(unsigned long)seq);return;}attachMechanism();name.toUpperCase();if(name!="ARM"&&name!="DUMP"){Serial.printf("NACK,%lu,BAD_SERVO\n",(unsigned long)seq);return;}activeServo=(name=="ARM")?&armServo:&dumpServo;servoPos=(name=="ARM")?armPos:dumpPos;servoTarget=constrain(target,0,180);servoSlew=constrain(slew,1.0f,120.0f);servoName=name;servoSeq=seq;servoBusy=true;servoLastStep=millis();servoDwellMs=constrain(dwell,0,10000);servoDwellUntil=0;servoDwelling=false;Serial.printf("ACK,%lu,%s\n",(unsigned long)seq,name.c_str());}
void serviceServo(){if(!servoBusy)return;uint32_t now=millis();if(servoDwelling){if((int32_t)(now-servoDwellUntil)>=0){servoBusy=false;servoDwelling=false;Serial.printf("DONE,%lu,%s\n",(unsigned long)servoSeq,servoName.c_str());}return;}uint32_t elapsed=now-servoLastStep;if(elapsed<20)return;servoLastStep=now;float delta=(float)servoTarget-servoPos;float step=servoSlew*((float)elapsed/1000.0f);if(fabsf(delta)<=step)servoPos=(float)servoTarget;else servoPos+=(delta>0?step:-step);if(servoName=="ARM")armPos=servoPos;else dumpPos=servoPos;activeServo->write((int)lroundf(servoPos));if(servoPos==(float)servoTarget){servoDwelling=true;servoDwellUntil=now+(uint32_t)servoDwellMs;}}
#endif

void parseLine(String line){line.trim();if(line=="HELLO,1"){Serial.println("HELLO_ACK,1,ESP32_ROVER,2");
#if INTEGRATED_MECHANISM
  Serial.println("HELLO_ACK,1,ESP32_MECHANISM,2");
#endif
  return;}
  if(line.startsWith("PING,")){Serial.println("PONG,"+line.substring(5));return;}
  if(line.startsWith("STOP,")){hostLeft=hostRight=0;hostSeen=true;lastHost=millis();stopAll();return;}
  if(line.startsWith("DRIVE,")){long seq,l,r; if(sscanf(line.c_str(),"DRIVE,%ld,%ld,%ld",&seq,&l,&r)==3&&l>=-255&&l<=255&&r>=-255&&r<=255){hostLeft=(int)l;hostRight=(int)r;hostSeen=true;lastHost=millis();}else Serial.println("ERR,0,BAD_DRIVE");return;}
#if INTEGRATED_MECHANISM
  if(line.startsWith("ACTION,")){long seq;char action[24];if(sscanf(line.c_str(),"ACTION,%ld,%23s",&seq,action)==2){String a=String(action);a.toUpperCase();if(a=="ARM_DOWN")beginServo(seq,"ARM",ARM_DOWN,30,300);else if(a=="ARM_UP")beginServo(seq,"ARM",ARM_UP,20,300);else if(a=="DUMP")beginServo(seq,"DUMP",DUMP_OPEN,30,600);else Serial.printf("NACK,%ld,BAD_ACTION\n",seq);}return;}
  if(line.startsWith("SERVO,")){long seq;char name[16];float angle,slew;int dwell;if(sscanf(line.c_str(),"SERVO,%ld,%15[^,],%f,%f,%d",&seq,name,&angle,&slew,&dwell)==5)beginServo(seq,String(name),angle,slew,dwell);else Serial.println("ERR,0,BAD_SERVO");return;}
  if(line.startsWith("CANCEL,")){long seq;if(sscanf(line.c_str(),"CANCEL,%ld",&seq)==1&&servoBusy&&((uint32_t)seq==servoSeq)){servoBusy=false;Serial.printf("NACK,%ld,CANCELLED\n",seq);}return;}
#endif
}
void readUSB(){while(Serial.available()){char c=(char)Serial.read();if(c=='\n'){parseLine(inputLine);inputLine="";}else if(c!='\r'&&inputLine.length()<150)inputLine+=c;else if(inputLine.length()>=150){inputLine="";Serial.println("ERR,0,LINE_TOO_LONG");}}}

// CH7 maintenance sequence: FR, RR(back-right), FL, RL(back-left). Requires CH5 STOP.
void serviceMotorTest(){bool high=rcValid && ch7Value>1500;String mode=rcMode();if(!high){if(testPhase!=0){stopAll();testPhase=0;}lastTestHigh=false;return;}if(!lastTestHigh){lastTestHigh=true;if(mode=="STOP"){testPhase=1;testMotor=0;testTimer=millis();stopAll();}else testPhase=0;}
  if(testPhase==0)return;static const int order[4]={1,3,0,2};uint32_t now=millis();if(testPhase==1){if(!rcValid||ch7Value<=1500||rcMode()!="STOP"){stopAll();testPhase=0;return;}oneMotor(order[testMotor],MOTOR_TEST_PWM);if(now-testTimer>=MOTOR_TEST_MS){stopAll();testPhase=2;testTimer=now;}}
  else if(testPhase==2&&now-testTimer>=MOTOR_TEST_GAP_MS){testMotor++;if(testMotor>=4){testPhase=0;stopAll();}else{testPhase=1;testTimer=now;}}}

void setup(){for(int i=0;i<4;i++){pinMode(DIR_PIN[i],OUTPUT);digitalWrite(DIR_PIN[i],LOW);}pwmBegin();stopAll();Serial.begin(BAUD);Serial2.begin(115200,SERIAL_8N1,RX_IBUS,-1);inputLine.reserve(160);}
void loop(){readIBUS();readUSB();serviceMotorTest();String mode=rcMode();
#if INTEGRATED_MECHANISM
  serviceServo();
#endif
  if(testPhase!=0){/* maintenance test owns drive output */}
  else if(mode=="MANUAL")driveSides(rcLeft,rcRight);
  else if(mode=="AUTO" && hostSeen && millis()-lastHost<=HOST_TIMEOUT_MS)driveSides(hostLeft,hostRight);
  else stopAll();
  if(millis()-lastTelemetry>=TELEMETRY_MS){lastTelemetry=millis();Serial.printf("RC,%s,%d,%d,%d,%d,%d,%d,%d\n",mode.c_str(),rcValid?ch5Value:0,rcValid?steerValue:0,rcValid?throttleValue:0,rcLeft,rcRight,rcValid?ch6Value:0,rcValid?ch7Value:0);}
}
