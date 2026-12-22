#include "Arduino.h"
#include "Preferences.h"
#include "config.hpp"
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <iostream>
uint32_t fakeMicros=0;
int fakeGPIO[40]={},fakeADC[40]={},fakePWM[2]={};
FakeSerial Serial;
std::vector<unsigned char> Preferences::data;
uint32_t micros(){return fakeMicros;}
uint32_t millis(){return fakeMicros/1000;}
void pinMode(uint8_t p,uint8_t mode){if(mode==INPUT_PULLUP)fakeGPIO[p]=HIGH;}
void digitalWrite(uint8_t p,uint8_t v){fakeGPIO[p]=v;}
int digitalRead(uint8_t p){return fakeGPIO[p];}
uint16_t analogRead(uint8_t p){return fakeADC[p];}
void analogReadResolution(int){}
void analogSetPinAttenuation(uint8_t,uint8_t){}
double ledcSetup(uint8_t,double f,uint8_t){return f;}
void ledcAttachPin(uint8_t,uint8_t){}
void ledcWrite(uint8_t ch,uint32_t d){fakePWM[ch]=d;}
void FakeSerial::printf(const char* fmt,...){char b[512];va_list a;va_start(a,fmt);vsnprintf(b,sizeof b,fmt,a);va_end(a);output+=b;}
void setup();
void loop();
void run(unsigned ms){for(unsigned i=0;i<ms;i+=5){fakeMicros+=5000;loop();}}
void command(const char* s){Serial.input+=s;Serial.input+="\n";run(5);}
void sensorAll(int v){for(auto p:lf::SENSOR_PINS)fakeADC[p]=v;}
void centered(){sensorAll(100);fakeADC[lf::SENSOR_PINS[2]]=3000;}
int main(){
    setup();assert(fakeGPIO[lf::STBY_PIN]==LOW);
    command("START");assert(fakeGPIO[lf::STBY_PIN]==LOW);
    command("CAL");sensorAll(100);run(4000);sensorAll(3000);run(4005);
    assert(!Preferences::data.empty()&&fakeGPIO[lf::STBY_PIN]==LOW);
    centered();command("START");run(100);
    assert(fakeGPIO[lf::STBY_PIN]==HIGH&&fakePWM[0]>0&&fakePWM[1]>0);
    command("GAINS 100 0 1"); // ignored while racing
    command("STOP");assert(fakeGPIO[lf::STBY_PIN]==LOW&&fakePWM[0]==0&&fakePWM[1]==0);
    command("START");run(10);fakeMicros+=60000;loop();assert(fakeGPIO[lf::STBY_PIN]==LOW);
    // Boot still does not arm, and saved calibration survives restart.
    setup();assert(fakeGPIO[lf::STBY_PIN]==LOW);
    command("START");run(10);assert(fakeGPIO[lf::STBY_PIN]==HIGH);
    fakeGPIO[lf::BUTTON_PIN]=LOW;loop();assert(fakeGPIO[lf::STBY_PIN]==LOW);
    run(50);assert(fakeGPIO[lf::STBY_PIN]==LOW); // held button cannot re-arm
    std::cout<<"PASS: mock firmware integration (calibration, persistence, start/stop, loop fault, button)\n";
}
