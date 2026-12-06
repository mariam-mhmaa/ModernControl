#include "furuta_ram_logger.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>
namespace {
constexpr uint32_t N=1001, DURATION_US=5000000, BAUD=115200;
constexpr float ARM_ANGLE=5.0f*3.14159265358979323846f/180.0f;
constexpr float STOP_ANGLE=20.0f*3.14159265358979323846f/180.0f;
struct Row { uint32_t t_us; float th0,w0,th1,w1,v,pwm; uint32_t enabled; };
static_assert(sizeof(Row)==32,"Unexpected Row layout");
struct Header { char magic[8]; uint32_t version,n,reason,checksum; };
static_assert(sizeof(Header)==24,"Unexpected Header layout");
static Row data[N];
static Header header;
static uint32_t n=0, t0=0, tick=0, reason=0, checksum=0, sent=0, zeros=0;
// 0 = waiting for explicit arm command, 1 = recording, 2 = latched off,
// 3 = sending after confirmed zero command, 4 = done; no auto-rearm.
static uint8_t state=0;
static bool started=false, terminalWritten=false;
static void finish(uint32_t why){state=2;reason=why;}
static bool valid(float th0,float w0,float th1,float w1,float v){
 return isfinite(th0)&&isfinite(w0)&&isfinite(th1)&&isfinite(w1)&&isfinite(v);
}
static void push(float th0,float w0,float th1,float w1,float v,float pwm,uint8_t en){
 if(n>=N)return;
 Row &r=data[n++]; r.t_us=tick-t0; r.th0=th0;r.w0=w0;r.th1=th1;r.w1=w1;r.v=v;r.pwm=pwm;r.enabled=en;
 const uint8_t *p=reinterpret_cast<const uint8_t*>(&r);
 for(unsigned i=0;i<sizeof(Row);++i)checksum+=p[i];
}
}
extern "C" uint8_t furuta_gate(float th0,float w0,float th1,float w1,float v,uint8_t relay){
 if(!started){Serial.begin(BAUD);started=true;}
 tick=micros();
 const bool ok=valid(th0,w0,th1,w1,v);
 if(state==0){
   // Check at most one byte per control invocation; no serial read during control.
   if(Serial.available()>0 && Serial.read()=='A'){
     if(ok && relay && fabsf(th1)<ARM_ANGLE){t0=tick;state=1;}
     else {if(Serial.availableForWrite()>=7)Serial.write((const uint8_t*)"REJECT\n",7);}
   }
 }
 if(state==1){
   if(!ok)finish(3);
   else if(!relay || fabsf(th1)>=STOP_ANGLE)finish(1);
   else if((uint32_t)(tick-t0)>=DURATION_US)finish(2);
   else if(n>=N-1)finish(4);
 }
 return state==1 ? 1 : 0;
}
extern "C" uint8_t furuta_record(float th0,float w0,float th1,float w1,float v,float pwm,uint8_t gate){
 if(state==1 && gate){push(th0,w0,th1,w1,v,pwm,1);}
 if(state==2){
   if(!terminalWritten){push(th0,w0,th1,w1,v,pwm,0);terminalWritten=true;}
   // Wait multiple complete control steps with zero signed PWM command.
   // This is NOT a measurement of motor voltage or independent power isolation.
   if(gate==0 && pwm==0.0f)++zeros;else zeros=0;
   if(zeros>=3){memcpy(header.magic,"FURPP001",8);header.version=1;header.n=n;header.reason=reason;header.checksum=checksum;state=3;}
 }
 if(state==3){
   // No serial write until the controller is latched disabled.
   const uint32_t total=sizeof(Header)+n*sizeof(Row);
   const uint8_t *p; uint32_t rem;
   if(sent<sizeof(Header)){p=reinterpret_cast<const uint8_t*>(&header)+sent;rem=sizeof(Header)-sent;}
   else {p=reinterpret_cast<const uint8_t*>(data)+(sent-sizeof(Header));rem=total-sent;}
   int room=Serial.availableForWrite();
   if(room>0 && rem>0){uint32_t chunk=rem;if(chunk>32)chunk=32;if(chunk>(uint32_t)room)chunk=(uint32_t)room;sent+=(uint32_t)Serial.write(p,chunk);}
   if(sent>=total)state=4;
 }
 return state;
}
