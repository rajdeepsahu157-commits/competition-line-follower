#pragma once
#include "pid.hpp"
#include "sensors.hpp"
#include "motion.hpp"
namespace lf {
enum class State { Stopped, Track, Junction, Turn, Recover, Fault };
enum class Reason { None, Manual, JunctionStop, LostTimeout, JunctionTimeout, LoopOverrun };
inline const char* stateName(State s) {
    switch(s){case State::Stopped:return "STOPPED";case State::Track:return "TRACK";
    case State::Junction:return "JUNCTION";case State::Turn:return "TURN";
    case State::Recover:return "RECOVER";case State::Fault:return "FAULT";}return "?";
}
inline const char* reasonName(Reason r) {
    switch(r){case Reason::None:return "NONE";case Reason::Manual:return "MANUAL";
    case Reason::JunctionStop:return "JUNCTION_STOP";case Reason::LostTimeout:return "LOST_TIMEOUT";
    case Reason::JunctionTimeout:return "JUNCTION_TIMEOUT";case Reason::LoopOverrun:return "LOOP_OVERRUN";}return "?";
}
class Controller {
    PID pid_;
    uint32_t entered_=0, edgeSince_=0, junctionSince_=0, centerSince_=0, maneuverSince_=0;
    bool edgePending_=false, junctionPending_=false, centerPending_=false, junctionArmed_=true, uturn_=false;
    int edgeDir_=0,lastDir_=1,turnDir_=1;
    float base_=0;
    void enter(State s,uint32_t now) {
        state=s;entered_=now; pid_.reset(); lastPid=PidResult{};
        edgePending_=junctionPending_=centerPending_=false;
        base_=0;
    }
    bool centerStable(const Frame& f,uint32_t now) {
        if(!f.centered()){centerPending_=false;return false;}
        if(!centerPending_){centerPending_=true;centerSince_=now;}
        return now-centerSince_>=tune.reacquireMs;
    }
    void startTurn(int dir,bool uturn,uint32_t now) {
        turnDir_=dir;lastDir_=dir;uturn_=uturn;enter(State::Turn,now);
    }
    void beginRecover(uint32_t now,bool newManeuver) {
        if(newManeuver)maneuverSince_=now;
        enter(State::Recover,now);
    }
public:
    Tune tune=testTune();
    State state=State::Stopped;
    Reason reason=Reason::None;
    PidResult lastPid;
    bool running() const { return state!=State::Stopped&&state!=State::Fault; }
    void stop(Reason why=Reason::Manual) {
        state=State::Stopped;reason=why;pid_.reset();lastPid=PidResult{};base_=0;
    }
    void fault(Reason why) { stop(why);state=State::Fault; }
    bool start(const Frame& f,uint32_t now) {
        if(running() || !f.centered())return false;
        lastDir_=1;junctionArmed_=true;reason=Reason::None;enter(State::Track,now);return true;
    }
    Drive step(const Frame& f,float dt,uint32_t now) {
        if(!running())return {};
        if(dt>MAX_LOOP_US/1000000.0f || dt<=0){fault(Reason::LoopOverrun);return {};}
        const uint32_t elapsed=now-entered_;
        switch(state) {
        case State::Track: {
            if(!f.visible){beginRecover(now,true);return pivot(lastDir_,tune.searchPwm);}
            if(!f.junction) {junctionPending_=false;junctionArmed_=true;}
            if(f.junction&&junctionArmed_){
                if(!junctionPending_){junctionPending_=true;junctionSince_=now;}
                if(now-junctionSince_>=tune.junctionDebounceMs){
                    junctionArmed_=false;
                    if(tune.junction==JunctionPolicy::Stop){stop(Reason::JunctionStop);return {};}
                    enter(State::Junction,now);
                    return {tune.minPwm,tune.minPwm};
                }
                return {tune.minPwm,tune.minPwm};
            }
            if(absf(f.position)>0.12f)lastDir_=sign(f.position);
            if(f.edge){
                if(!edgePending_||edgeDir_!=f.edge){edgePending_=true;edgeDir_=f.edge;edgeSince_=now;}
                if(now-edgeSince_>=tune.edgeDebounceMs){
                    maneuverSince_=now;startTurn(f.edge,false,now);return pivot(turnDir_,tune.pivotPwm);
                }
            }else edgePending_=false;
            lastPid=pid_.step(f.position,dt,tune,tune.turnLimit);
            const float goal=clamp(tune.maxPwm-tune.curveSlow*absf(f.position)-tune.rateSlow*absf(lastPid.rate),
                                  tune.minPwm,tune.maxPwm);
            base_+=clamp(goal-base_,-tune.decel*dt,tune.accel*dt);
            return mix(base_,lastPid.output);
        }
        case State::Junction:
            if(elapsed>=tune.junctionClearMs){fault(Reason::JunctionTimeout);return {};}
            if(elapsed<tune.junctionApproachMs)return {tune.minPwm,tune.minPwm};
            if(tune.junction!=JunctionPolicy::Straight){
                maneuverSince_=now;startTurn(tune.junction==JunctionPolicy::Left?-1:1,tune.junction==JunctionPolicy::UTurn,now);
                return pivot(turnDir_,tune.pivotPwm);
            }
            if(!f.visible){beginRecover(now,true);return pivot(lastDir_,tune.searchPwm);}
            if(centerStable(f,now)){enter(State::Track,now);return {};}
            return {tune.minPwm,tune.minPwm};
        case State::Turn:
            if(now-maneuverSince_>=tune.recoveryMaxMs){fault(Reason::LostTimeout);return {};}
            if(elapsed>=tune.turnMaxMs){beginRecover(now,false);return pivot(lastDir_,tune.searchPwm);}
            if(elapsed>=(uturn_?tune.uTurnMinMs:tune.turnMinMs)&&centerStable(f,now)){
                enter(State::Track,now);return {};
            }
            return pivot(turnDir_,tune.pivotPwm);
        case State::Recover: {
            if(now-maneuverSince_>=tune.recoveryMaxMs){fault(Reason::LostTimeout);return {};}
            if(centerStable(f,now)){enter(State::Track,now);return {};}
            // Search last-known side, then sweep back across the expected line.
            int dir=elapsed<260?lastDir_:(elapsed<800?-lastDir_:lastDir_);
            return pivot(dir,tune.searchPwm);
        }
        default:return {};
        }
    }
};
}
