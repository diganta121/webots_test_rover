/*
  Safe mechanism-controller protocol shell.
  Actual actuator pins/driver type/limit switches were not supplied, so motion is deliberately
  disabled until MECHANISM_CONFIGURED is set true and the hooks are implemented/tested.
  Laptop sequence: ACTION,seq,ARM_DOWN -> DONE; drive 0.30m via motor controller;
                  ACTION,seq,ARM_UP -> DONE. DUMP is a separate action.
*/
#include <Arduino.h>
static const bool MECHANISM_CONFIGURED=false;
String line; bool busy=false; uint32_t activeSeq=0; String activeAction; uint32_t started=0;
bool startAction(const String &a){ if(!MECHANISM_CONFIGURED)return false; /* TODO: actuate and return immediately */ return false; }
bool actionDone(){ return false; /* TODO: read limit switch / actuator state */ }
void stopAction(){ /* TODO: disable actuator outputs immediately */ }
void handle(String s){s.trim();if(s=="HELLO,1"){Serial.println("HELLO_ACK,1,ESP32_MECHANISM,1");return;}if(!s.startsWith("ACTION,"))return;int a=s.indexOf(','),b=s.indexOf(',',a+1);if(b<0)return;uint32_t seq=s.substring(a+1,b).toInt();String act=s.substring(b+1);if(busy){Serial.printf("NACK,%lu,BUSY\n",(unsigned long)seq);return;}if(!startAction(act)){Serial.printf("NACK,%lu,ACTUATOR_NOT_CONFIGURED\n",(unsigned long)seq);return;}busy=true;activeSeq=seq;activeAction=act;started=millis();Serial.printf("ACK,%lu,%s\n",(unsigned long)seq,act.c_str());}
void setup(){Serial.begin(115200);line.reserve(100);}
void loop(){while(Serial.available()){char c=Serial.read();if(c=='\n'){handle(line);line="";}else if(c!='\r'&&line.length()<100)line+=c;}if(busy){if(millis()-started>120000){stopAction();Serial.printf("NACK,%lu,TIMEOUT\n",(unsigned long)activeSeq);busy=false;}else if(actionDone()){Serial.printf("DONE,%lu,%s\n",(unsigned long)activeSeq,activeAction.c_str());busy=false;}}}
