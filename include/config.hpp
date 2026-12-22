#pragma once
#include <stdint.h>
namespace lf {
constexpr unsigned N = 5;
constexpr int PWM_MAX = 255;
constexpr uint32_t PERIOD_US = 5000; // 200 Hz target
constexpr uint32_t MAX_LOOP_US = 40000;
constexpr uint8_t SENSOR_PINS[N] = {36, 39, 34, 35, 32}; // left to right, classic ESP32 ADC1
constexpr bool DIGITAL_SENSOR = false; // true for comparator/DO-only boards
constexpr bool DEFAULT_RAW_BLACK_HIGH = true;
constexpr bool DEFAULT_BLACK_LINE = true;
constexpr uint8_t LEFT_IN1=25, LEFT_IN2=26, LEFT_PWM=27;
constexpr uint8_t RIGHT_IN1=14, RIGHT_IN2=13, RIGHT_PWM=23;
constexpr uint8_t STBY_PIN=22, BUTTON_PIN=21;
constexpr bool INVERT_LEFT=false, INVERT_RIGHT=false;
constexpr uint32_t PWM_FREQ=20000;
constexpr uint32_t CAL_MS=8000;
constexpr uint16_t MIN_CAL_SPAN=180;
constexpr float SENSOR_ALPHA=0.60f;
constexpr float ACTIVE_ON=0.58f, ACTIVE_OFF=0.42f;
constexpr float MIN_WEIGHT=0.32f;
constexpr float DETECT_PEAK=0.58f;

inline float clamp(float x,float lo,float hi) { return x<lo?lo:(x>hi?hi:x); }
inline float absf(float x) { return x<0?-x:x; }
inline int sign(float x) { return x<0?-1:1; }
enum class JunctionPolicy { Straight, Left, Right, UTurn, Stop };
struct Tune {
    float kp=85, ki=0, kd=0.85f; // PWM / normalized error; Ki and Kd use seconds
    float dTau=0.025f, integralLimit=55;
    float maxPwm=140, minPwm=70;
    float curveSlow=65, rateSlow=0.8f;
    float turnLimit=120, pivotPwm=90, searchPwm=75;
    float accel=400, decel=950; // PWM/sec
    float leftTrim=1, rightTrim=1;
    uint32_t junctionDebounceMs=30, junctionApproachMs=65, junctionClearMs=900;
    uint32_t edgeDebounceMs=45, turnMinMs=110, uTurnMinMs=330, turnMaxMs=850;
    uint32_t recoveryMaxMs=1500, reacquireMs=25;
    JunctionPolicy junction=JunctionPolicy::Straight;
};
inline Tune testTune() { return Tune{}; }
inline Tune raceTune() {
    Tune t; t.maxPwm=220; t.minPwm=100; t.curveSlow=105; t.rateSlow=1.1f;
    t.turnLimit=170; t.pivotPwm=115; t.searchPwm=85; t.accel=620; t.decel=1450;
    return t;
}
}
