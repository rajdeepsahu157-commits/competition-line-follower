#include <Arduino.h>
#include <Preferences.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <initializer_list>
#include "controller.hpp"
using namespace lf;

namespace {
class HardwareMotor {
    bool enabled_=false;
    int direction_[2]={0,0};
    void one(int i,uint8_t a,uint8_t b,float pwm,bool invert) {
        int duty=int(roundf(clamp(pwm,-PWM_MAX,PWM_MAX)));
        if(invert)duty=-duty;
        int dir=(duty>0)-(duty<0);
        if(dir!=direction_[i]){
            ledcWrite(i,0);
            digitalWrite(a,dir>0?HIGH:LOW);
            digitalWrite(b,dir<0?HIGH:LOW);
            direction_[i]=dir;
        }
        ledcWrite(i,abs(duty));
    }
public:
    bool begin() {
        pinMode(STBY_PIN,OUTPUT);digitalWrite(STBY_PIN,LOW);
        for(uint8_t p:{LEFT_IN1,LEFT_IN2,RIGHT_IN1,RIGHT_IN2}){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
        bool ok=ledcSetup(0,PWM_FREQ,8)>0 && ledcSetup(1,PWM_FREQ,8)>0;
        if(ok){ledcAttachPin(LEFT_PWM,0);ledcAttachPin(RIGHT_PWM,1);stop();}
        return ok;
    }
    void stop(){
        digitalWrite(STBY_PIN,LOW);enabled_=false;
        ledcWrite(0,0);ledcWrite(1,0);
        digitalWrite(LEFT_IN1,LOW);digitalWrite(LEFT_IN2,LOW);
        digitalWrite(RIGHT_IN1,LOW);digitalWrite(RIGHT_IN2,LOW);
        direction_[0]=direction_[1]=0;
    }
    void apply(Drive d){
        one(0,LEFT_IN1,LEFT_IN2,d.left,INVERT_LEFT);
        one(1,RIGHT_IN1,RIGHT_IN2,d.right,INVERT_RIGHT);
        if(!enabled_){digitalWrite(STBY_PIN,HIGH);enabled_=true;}
    }
} motor;

Sensors sensors;
Controller ctrl;
MotorSlew slew;
Frame frame;
Drive applied;
uint16_t raw[N]={};
bool hwOK=false, calibrating=false, telemetry=false;
Calibration pendingCal;
uint32_t calStarted=0,lastTick=0,lastTelemetry=0;
constexpr uint32_t CAL_MAGIC=0x4c463501;
struct StoredCal {uint32_t magic;uint16_t lo[N],hi[N];uint32_t checksum;};
uint32_t checksum(const StoredCal& s){
    uint32_t x=s.magic;
    for(unsigned i=0;i<N;++i){x=x*16777619u^s.lo[i];x=x*16777619u^s.hi[i];}
    return x;
}
bool loadCal(){
    Preferences prefs;
    if(!prefs.begin("linefollow",true))return false;
    StoredCal b{};
    size_t n=prefs.getBytesLength("cal");
    bool ok=n==sizeof(b)&&prefs.getBytes("cal",&b,sizeof(b))==sizeof(b);
    prefs.end();
    if(!ok||b.magic!=CAL_MAGIC||b.checksum!=checksum(b))return false;
    Calibration c;
    for(unsigned i=0;i<N;++i){c.low[i]=b.lo[i];c.high[i]=b.hi[i];}
    if(!c.valid())return false;
    sensors.cal=c;return true;
}
bool saveCal(){
    StoredCal b{};b.magic=CAL_MAGIC;
    for(unsigned i=0;i<N;++i){b.lo[i]=sensors.cal.low[i];b.hi[i]=sensors.cal.high[i];}
    b.checksum=checksum(b);
    Preferences prefs;
    if(!prefs.begin("linefollow",false))return false;
    bool ok=prefs.putBytes("cal",&b,sizeof(b))==sizeof(b);prefs.end();return ok;
}
void readRaw(){
    for(unsigned i=0;i<N;++i)
        raw[i]=sensors.digital?uint16_t(digitalRead(SENSOR_PINS[i])):uint16_t(analogRead(SENSOR_PINS[i]));
}
void disableMotors(){motor.stop();slew.reset();applied=Drive{};}
void stopRobot(){
    calibrating=false;ctrl.stop();disableMotors();
}
void startRobot(){
    if(!hwOK||calibrating||ctrl.running()||!sensors.ready()){
        if(!ctrl.running()) Serial.println("ERR: motor setup/calibration not ready");
        return;
    }
    readRaw();sensors.reset();frame=sensors.update(raw);
    if(!ctrl.start(frame,millis())){Serial.println("ERR: place robot centered over line");return;}
    slew.reset();lastTick=micros();
    // No blocking serial writes after arming.
}
void beginCal(){
    if(sensors.digital){Serial.println("Digital mode: tune module thresholds; no ADC calibration.");return;}
    disableMotors();ctrl.stop();pendingCal.reset();calStarted=millis();calibrating=true;
    Serial.println("CAL: motors disabled. Sweep EVERY sensor over black AND white for 8 seconds.");
}
void rawReport(){
    Serial.print("raw:");
    for(unsigned i=0;i<N;++i)Serial.printf(" %u",(unsigned)raw[i]);
    Serial.printf(" | mask=%02X pos=%.3f visible=%d ready=%d\n",unsigned(frame.mask),frame.position,frame.visible,sensors.ready());
}
void help(){
    Serial.println("START | STOP | CAL | RAW | STATUS | HELP | TELEM ON/OFF");
    Serial.println("TRACK BLACK/WHITE | BLACKLEVEL HIGH/LOW | PROFILE TEST/RACE");
    Serial.println("GAINS kp ki kd | TRIM left right | JUNCTION STRAIGHT/LEFT/RIGHT/UTURN/STOP");
    Serial.println("Settings (except calibration) are RAM-only. Change defaults in include/config.hpp.");
}
void status(){
    Serial.printf("%s reason=%s calibrated=%d mode=%s black_raw=%s\n",
        calibrating?"CAL":stateName(ctrl.state),reasonName(ctrl.reason),sensors.ready(),
        sensors.blackLine?"BLACK":"WHITE",sensors.rawBlackHigh?"HIGH":"LOW");
    Serial.printf("kp=%.3f ki=%.3f kd=%.3f maxPWM=%.0f minPWM=%.0f trim=%.2f/%.2f junction=%u\n",
        ctrl.tune.kp,ctrl.tune.ki,ctrl.tune.kd,ctrl.tune.maxPwm,ctrl.tune.minPwm,
        ctrl.tune.leftTrim,ctrl.tune.rightTrim,unsigned(ctrl.tune.junction));
}
void command(char* s){
    // Motor stop is always accepted. All other tuning requires stopped motors.
    if(!strcmp(s,"STOP")){stopRobot();Serial.println("STOPPED");return;}
    if(!strcmp(s,"TELEM ON")){telemetry=true;return;}
    if(!strcmp(s,"TELEM OFF")){telemetry=false;return;}
    if(ctrl.running())return;
    if(!strcmp(s,"START")){startRobot();return;}
    if(!strcmp(s,"HELP")){help();return;}
    if(!strcmp(s,"STATUS")){status();return;}
    if(!strcmp(s,"RAW")){rawReport();return;}
    if(calibrating){Serial.println("ERR: calibration active; wait or STOP");return;}
    if(!strcmp(s,"CAL")){beginCal();return;}
    if(!strcmp(s,"TRACK BLACK")){sensors.blackLine=true;sensors.reset();}
    else if(!strcmp(s,"TRACK WHITE")){sensors.blackLine=false;sensors.reset();}
    else if(!strcmp(s,"BLACKLEVEL HIGH")){sensors.rawBlackHigh=true;sensors.reset();}
    else if(!strcmp(s,"BLACKLEVEL LOW")){sensors.rawBlackHigh=false;sensors.reset();}
    else if(!strcmp(s,"PROFILE TEST")){ctrl.tune=testTune();}
    else if(!strcmp(s,"PROFILE RACE")){ctrl.tune=raceTune();}
    else if(!strcmp(s,"JUNCTION STRAIGHT"))ctrl.tune.junction=JunctionPolicy::Straight;
    else if(!strcmp(s,"JUNCTION LEFT"))ctrl.tune.junction=JunctionPolicy::Left;
    else if(!strcmp(s,"JUNCTION RIGHT"))ctrl.tune.junction=JunctionPolicy::Right;
    else if(!strcmp(s,"JUNCTION UTURN"))ctrl.tune.junction=JunctionPolicy::UTurn;
    else if(!strcmp(s,"JUNCTION STOP"))ctrl.tune.junction=JunctionPolicy::Stop;
    else {
        float p,i,d;char extra;
        if(sscanf(s,"GAINS %f %f %f %c",&p,&i,&d,&extra)==3 && isfinite(p)&&isfinite(i)&&isfinite(d)&&
            p>=0&&p<=300&&i>=0&&i<=150&&d>=0&&d<=15){ctrl.tune.kp=p;ctrl.tune.ki=i;ctrl.tune.kd=d;}
        else if(sscanf(s,"TRIM %f %f %c",&p,&i,&extra)==2 && isfinite(p)&&isfinite(i)&&p>=0.5f&&p<=1.5f&&i>=0.5f&&i<=1.5f){
            ctrl.tune.leftTrim=p;ctrl.tune.rightTrim=i;
        }else{Serial.println("ERR: command/value; HELP");return;}
    }
    Serial.println("OK");
}
void pollSerial(){
    static char buffer[80];static unsigned used=0;static bool overflow=false;
    // Limit bytes per iteration so serial input cannot starve the control loop.
    for(unsigned n=0;n<32 && Serial.available();++n){
        char ch=char(Serial.read());
        if(ch=='\r')continue;
        if(ch=='\n'){
            if(!overflow&&used){buffer[used]=0;command(buffer);}
            used=0;overflow=false;
        }else if(used<sizeof(buffer)-1 && !overflow)buffer[used++]=ch;
        else overflow=true;
    }
}
void pollButton(){
    static bool stable=digitalRead(BUTTON_PIN), previous=stable;
    static uint32_t changed=0;
    bool read=digitalRead(BUTTON_PIN);
    if(read!=previous){previous=read;changed=millis();}
    // Stop immediately on any asserted input while running; debounce restarts.
    if(!read&&previous==LOW&&stable==HIGH&&ctrl.running()){stopRobot();stable=LOW;return;}
    if(read!=stable&&millis()-changed>=35){
        stable=read;
        if(!stable){if(calibrating)stopRobot();else startRobot();}
    }
}
void emitTelemetry(uint32_t now){
    if(!telemetry||now-lastTelemetry<50)return;
    lastTelemetry=now;
    char b[120];
    int n=snprintf(b,sizeof(b),"%lu,%s,%02X,%.3f,%.1f,%.1f,%.1f,%.1f,%.0f,%.0f,%s\n",
       (unsigned long)now,calibrating?"CAL":stateName(ctrl.state),unsigned(frame.mask),frame.position,
       ctrl.lastPid.p,ctrl.lastPid.i,ctrl.lastPid.d,ctrl.lastPid.output,applied.left,applied.right,reasonName(ctrl.reason));
    if(n>0&&n<int(sizeof(b))&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)b,n);
}
}
void setup(){
    ctrl.stop();slew.reset();calibrating=false;
    hwOK=motor.begin();
    pinMode(BUTTON_PIN,INPUT_PULLUP);
    Serial.begin(115200);
    for(unsigned i=0;i<N;++i)pinMode(SENSOR_PINS[i],INPUT);
    if(!sensors.digital){
        analogReadResolution(12);
        for(unsigned i=0;i<N;++i)analogSetPinAttenuation(SENSOR_PINS[i],ADC_11db);
        loadCal();
    }
    lastTick=micros();
    Serial.println("Competition Line Follower | Motors disabled | HELP");
    if(!hwOK)Serial.println("ERR: PWM setup failed");
    if(!sensors.ready())Serial.println("CAL required before START");
}
void loop(){
    pollButton();pollSerial();
    uint32_t nowUs=micros(),elapsed=nowUs-lastTick;
    if(elapsed<PERIOD_US)return;
    lastTick=nowUs;
    uint32_t now=millis();
    if(ctrl.running()&&elapsed>MAX_LOOP_US){
        ctrl.fault(Reason::LoopOverrun);disableMotors();emitTelemetry(now);return;
    }
    readRaw();
    if(calibrating){
        pendingCal.observe(raw);
        if(now-calStarted>=CAL_MS){
            calibrating=false;
            if(pendingCal.valid()){
                sensors.cal=pendingCal;sensors.reset();
                Serial.println(saveCal()?"CAL OK: saved":"CAL OK: RAM only; save failed");
            }else Serial.println("CAL FAILED: insufficient range; previous calibration unchanged");
        }
    }
    frame=sensors.update(raw);
    if(ctrl.running()){
        float dt=elapsed/1000000.0f;
        Drive target=ctrl.step(frame,dt,now);
        if(ctrl.running()){
            applied=slew.step(target,dt,ctrl.tune);
            motor.apply(applied);
        }else disableMotors();
    }
    emitTelemetry(now);
}
