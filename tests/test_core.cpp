#include <iostream>
#include <cassert>
#include <cmath>
#include "controller.hpp"
using namespace lf;
static bool near(float a,float b,float tol=0.02f){return std::fabs(a-b)<tol;}
static Frame fromMask(uint8_t mask) {
    Sensors s;s.digital=true;s.rawBlackHigh=true;s.blackLine=true;
    uint16_t raw[N];for(unsigned i=0;i<N;++i)raw[i]=(mask>>i)&1;
    return s.update(raw);
}
void sensorsTest(){
    Sensors s;
    assert(!s.ready());uint16_t a[N]={100,100,100,100,100},b[N]={3100,3100,3100,3100,3100};
    s.cal.observe(a);assert(!s.ready());s.cal.observe(b);assert(s.ready());
    uint16_t r[N]={100,100,3100,100,100};
    Frame center=s.update(r);assert(center.centered()&&near(center.position,0));
    uint16_t v[N]={100,100,100,100,3100};s.reset();
    Frame right=s.update(v);assert(right.edge==1&&near(right.position,1));
    s.blackLine=false;s.reset();
    uint16_t w[N]={3100,3100,100,3100,3100};assert(s.update(w).centered());
    s.rawBlackHigh=false;s.reset();assert(s.update(r).centered());
    assert(fromMask(31).junction);
    assert(!fromMask(0).visible);
    assert(fromMask(1).edge==-1);
    assert(fromMask(24).edge==1);
    assert(near(fromMask(6).position,-.25f));
}
void pidTest(){
    PID p;Tune t;t.kp=100;t.ki=0;t.kd=0;
    assert(near(p.step(.5,.005,t,120).output,50));
    assert(near(p.step(-.5,.005,t,120).output,-50));
    p.reset();t.kd=1;
    assert(near(p.step(.6,.005,t,120).d,0));
    auto r=p.step(.2,.005,t,120);assert(r.d<0&&r.rate<0);
    p.reset();t.kd=0;t.ki=100;
    for(int i=0;i<1000;++i)r=p.step(1,.005,t,60);
    assert(near(r.output,60)&&near(r.i,0)); // no windup under saturation
    p.reset();t.kp=0;
    for(int i=0;i<1000;++i)r=p.step(.5,.005,t,120);
    assert(near(r.i,t.integralLimit)); // integral bound
    assert(p.step(-.5,.005,t,120).i<r.i);
}
void motionTest(){
    Drive d=mix(220,100);assert(near(d.left,255)&&near(d.right,55));
    d=mix(220,-100);assert(near(d.right,255)&&near(d.left,55));
    Tune t;MotorSlew m;
    d=m.step({255,255},.005,t);assert(near(d.left,2));
    d=m.step({-255,-255},.005,t);assert(near(d.left,0));
    d=m.step({-255,-255},.005,t);assert(d.left<0);
    m.reset();d=m.step({0,0},.005,t);assert(near(d.left,0));
}
void recoveryTest(){
    Controller c;auto center=fromMask(4);auto right=fromMask(16);auto lost=fromMask(0);
    assert(!c.start(lost,0));assert(c.start(center,0));
    c.step(right,.005,5);
    auto d=c.step(lost,.005,10);assert(c.state==State::Recover&&d.left>0&&d.right<0);
    d=c.step(lost,.005,300);assert(d.left<0);
    for(uint32_t ms=305;ms<=340;ms+=5)c.step(center,.005,ms);
    assert(c.state==State::Track);
    c.step(lost,.005,350);
    d=c.step(lost,.005,1850);assert(c.state==State::Fault&&c.reason==Reason::LostTimeout&&near(d.left,0));
    assert(c.start(center,1855));
    d=c.step(center,.05,1905);assert(c.state==State::Fault&&c.reason==Reason::LoopOverrun&&near(d.right,0));
}
void junctionTest(){
    auto center=fromMask(4);auto all=fromMask(31);
    for(auto policy:{JunctionPolicy::Straight,JunctionPolicy::Left,JunctionPolicy::Right,JunctionPolicy::UTurn,JunctionPolicy::Stop}){
        Controller c;c.tune.junction=policy;assert(c.start(center,0));
        Drive d;
        for(uint32_t ms=5;ms<=40;ms+=5)d=c.step(all,.005,ms);
        if(policy==JunctionPolicy::Stop){assert(c.state==State::Stopped);continue;}
        assert(c.state==State::Junction);
        d=c.step(all,.005,110);
        if(policy==JunctionPolicy::Straight){
            assert(c.state==State::Junction);
            for(uint32_t ms=115;ms<=150;ms+=5)c.step(center,.005,ms);
            assert(c.state==State::Track);
        }else{
            assert(c.state==State::Turn);
            assert((policy==JunctionPolicy::Left)?d.left<0:d.left>0);
            uint32_t minimum=policy==JunctionPolicy::UTurn?c.tune.uTurnMinMs:c.tune.turnMinMs;
            c.step(center,.005,110+minimum-5);assert(c.state==State::Turn);
            for(uint32_t ms=110+minimum;ms<=110+minimum+30;ms+=5)c.step(center,.005,ms);
            assert(c.state==State::Track);
        }
    }
    Controller c;assert(c.start(center,0));
    for(uint32_t ms=5;ms<=40;ms+=5)c.step(all,.005,ms);
    c.step(all,.005,1000);assert(c.state==State::Fault&&c.reason==Reason::JunctionTimeout);
}
void cornerTest(){
    Controller c;auto center=fromMask(4);auto edge=fromMask(1);
    assert(c.start(center,0));Drive d;
    for(uint32_t ms=5;ms<=55;ms+=5)d=c.step(edge,.005,ms);
    assert(c.state==State::Turn&&d.left<0&&d.right>0);
    for(uint32_t ms=55;ms<=55+c.tune.turnMinMs+35;ms+=5)c.step(center,.005,ms);
    assert(c.state==State::Track);
}
void adaptiveSpeedTest(){
    Controller straight,curve;auto center=fromMask(4);auto offset=fromMask(8);
    assert(straight.start(center,0)&&curve.start(center,0));Drive a,b;
    for(uint32_t ms=5;ms<600;ms+=5){a=straight.step(center,.005,ms);b=curve.step(offset,.005,ms);}
    assert(a.left+a.right>b.left+b.right);
    assert(b.left>b.right);
}
// Toy second-order lateral dynamics ONLY; verifies derivative damping on a
// synthetic model, not real tire friction, motor speed or competition performance.
static float modeledOvershoot(float kd){
    Tune t;t.kp=85;t.ki=0;t.kd=kd;
    PID pid;float error=.7f,velocity=0,overshoot=0;
    for(int i=0;i<600;++i){
        float u=pid.step(error,.005f,t,120).output;
        velocity+=(-2.0f*u-.15f*velocity)*.005f;
        error+=velocity*.005f;
        if(error<0 && -error>overshoot)overshoot=-error;
    }
    return overshoot;
}
void dampingTest(){
    float pOnly=modeledOvershoot(0),pd=modeledOvershoot(.85f);
    assert(pOnly>0.1f&&pd<pOnly);
    std::cout<<"Toy-model overshoot (normalized units, not measured): P="<<pOnly<<" PD="<<pd<<"\n";
}
void rolloverTest(){
    Controller c;auto center=fromMask(4),lost=fromMask(0);
    uint32_t now=UINT32_MAX-10;assert(c.start(center,now));
    c.step(lost,.005,now+5);c.step(lost,.005,now+5+c.tune.recoveryMaxMs);
    assert(c.state==State::Fault);
}
int main(){
    sensorsTest();pidTest();motionTest();recoveryTest();junctionTest();cornerTest();adaptiveSpeedTest();rolloverTest();dampingTest();
    std::cout<<"PASS: 9 test groups (sensors, PID, motion, recovery, junctions, corners, speed, timer rollover, synthetic damping)\n";
}
