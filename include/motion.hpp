#pragma once
#include "config.hpp"
namespace lf {
struct Drive {
    float left=0,right=0;
    Drive()=default;
    Drive(float l,float r):left(l),right(r){}
};
inline Drive mix(float base,float correction) {
    // Reserve PWM headroom instead of clipping away differential steering.
    correction=clamp(correction,-PWM_MAX,PWM_MAX);
    base=clamp(base,0,PWM_MAX-absf(correction));
    return {base+correction,base-correction};
}
inline Drive pivot(int direction,float pwm) { return {direction*pwm,-direction*pwm}; }
class MotorSlew {
    Drive actual_;
    static float next(float current,float target,float dt,const Tune& t) {
        // Decelerate to neutral before changing direction, at least one zero update.
        if(current*target<0) target=0;
        float step=(absf(target)>absf(current)?t.accel:t.decel)*dt;
        return current+clamp(target-current,-step,step);
    }
public:
    void reset(){actual_=Drive{};}
    Drive step(Drive target,float dt,const Tune&t) {
        target.left=clamp(target.left*t.leftTrim,-PWM_MAX,PWM_MAX);
        target.right=clamp(target.right*t.rightTrim,-PWM_MAX,PWM_MAX);
        actual_.left=next(actual_.left,target.left,dt,t);
        actual_.right=next(actual_.right,target.right,dt,t);
        return actual_;
    }
};
}
