#pragma once
#include "config.hpp"
namespace lf {
struct Calibration {
    uint16_t low[N], high[N];
    Calibration() { reset(); }
    void reset() { for(unsigned i=0;i<N;++i){low[i]=4095;high[i]=0;} }
    void observe(const uint16_t raw[N]) {
        for(unsigned i=0;i<N;++i) { if(raw[i]<low[i])low[i]=raw[i]; if(raw[i]>high[i])high[i]=raw[i]; }
    }
    bool valid() const {
        for(unsigned i=0;i<N;++i)
            if(high[i]>4095 || low[i]>=high[i] || high[i]-low[i]<MIN_CAL_SPAN) return false;
        return true;
    }
};
struct Frame {
    float strength[N]={};
    float position=0, peak=0, confidence=0;
    uint8_t mask=0, count=0;
    bool visible=false, junction=false;
    int edge=0;
    bool centered() const { return visible && !junction && (mask&4) && absf(position)<=0.30f; }
};
class Sensors {
    float filtered_[N]={};
    uint8_t mask_=0;
    bool initialized_=false;
public:
    Calibration cal;
    bool digital=DIGITAL_SENSOR, rawBlackHigh=DEFAULT_RAW_BLACK_HIGH, blackLine=DEFAULT_BLACK_LINE;
    bool ready() const { return digital || cal.valid(); }
    void reset() { initialized_=false; mask_=0; }
    Frame update(const uint16_t raw[N]) {
        Frame f;
        if(!ready())return f;
        const bool lineHigh=(rawBlackHigh==blackLine);
        float sum=0, weighted=0;
        for(unsigned i=0;i<N;++i) {
            float v=digital?(raw[i]?1.0f:0.0f):clamp((float(raw[i])-cal.low[i])/(cal.high[i]-cal.low[i]),0,1);
            if(!lineHigh)v=1-v;
            filtered_[i]=(!initialized_||digital)?v:filtered_[i]+SENSOR_ALPHA*(v-filtered_[i]);
            v=filtered_[i]; f.strength[i]=v;
            if(v>=((mask_&(1u<<i))?ACTIVE_OFF:ACTIVE_ON)) f.mask |= uint8_t(1u<<i);
            if(v>f.peak)f.peak=v;
            float w=v>MIN_WEIGHT?v-MIN_WEIGHT:0;
            sum+=w; weighted+=w*(float(i)-2)*0.5f;
            if(f.mask&(1u<<i))++f.count;
        }
        initialized_=true; mask_=f.mask;
        f.visible=(sum>0 && f.peak>=DETECT_PEAK && f.count>0);
        if(sum>0) f.position=weighted/sum;
        f.confidence=clamp(sum/(1-MIN_WEIGHT),0,1);
        f.junction=f.visible && (f.mask&1) && (f.mask&16) && f.count>=3;
        if(f.visible && !f.junction && !(f.mask&4)) {
            if((f.mask&1) && !(f.mask&24)) f.edge=-1;
            if((f.mask&16) && !(f.mask&3)) f.edge=1;
        }
        return f;
    }
};
}
