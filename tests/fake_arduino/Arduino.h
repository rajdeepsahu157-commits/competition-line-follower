#pragma once
// Minimal test double for Arduino ESP32 v2 APIs; NOT a hardware emulator.
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <string>
using std::size_t;
constexpr uint8_t HIGH=1,LOW=0,OUTPUT=1,INPUT=0,INPUT_PULLUP=2,ADC_11db=3;
extern uint32_t fakeMicros;
extern int fakeGPIO[40],fakeADC[40],fakePWM[2];
uint32_t micros();
uint32_t millis();
void pinMode(uint8_t,uint8_t);
void digitalWrite(uint8_t,uint8_t);
int digitalRead(uint8_t);
uint16_t analogRead(uint8_t);
void analogReadResolution(int);
void analogSetPinAttenuation(uint8_t,uint8_t);
double ledcSetup(uint8_t,double,uint8_t);
void ledcAttachPin(uint8_t,uint8_t);
void ledcWrite(uint8_t,uint32_t);
struct FakeSerial {
    std::string input,output;
    void begin(unsigned){}
    int available(){return int(input.size());}
    int read(){int c=input.front();input.erase(0,1);return c;}
    int availableForWrite(){return 128;}
    size_t write(const uint8_t* b,size_t n){output.append(reinterpret_cast<const char*>(b),n);return n;}
    void print(const char* s){output+=s;}
    void println(const char* s){output+=s;output+="\n";}
    void printf(const char* fmt,...);
};
extern FakeSerial Serial;
