#pragma once
#include "config.hpp"
namespace lf {
struct PidResult { float p=0,i=0,d=0,output=0,rate=0; };
class PID {
    float prev_=0, rate_=0, integral_=0;
    bool first_=true;
public:
    void reset(){prev_=rate_=integral_=0;first_=true;}
    PidResult step(float error,float dt,const Tune& t,float limit) {
        PidResult r;
        dt=clamp(dt,0.001f,0.04f);
        const float derivative=first_?0:(error-prev_)/dt;
        first_=false; prev_=error;
        const float a=dt/(dt+clamp(t.dTau,0.001f,1));
        rate_+=a*(derivative-rate_);
        r.rate=rate_; r.p=t.kp*error; r.d=t.kd*rate_;
        if(t.ki<=0) integral_=0;
        else {
            float candidate=clamp(integral_+t.ki*error*dt,-t.integralLimit,t.integralLimit);
            float trial=r.p+r.d+candidate;
            // Conditional integration: accept if unsaturated or unwinding saturation.
            if(absf(trial)<=limit || (trial>limit&&error<0) || (trial<-limit&&error>0))
                integral_=candidate;
        }
        r.i=integral_;
        r.output=clamp(r.p+r.i+r.d,-limit,limit);
        return r;
    }
};
}
