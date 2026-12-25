#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace kura_match {
// Booster WAIT_RESUME -> PLACEMENT -> UNPLACEMENT -> EXECUTE, decoupled from ROS.
// KURA owns target generation and football actions; this class owns phase timing.
struct PlacementPolicy {
    enum class Phase { None, WaitResume, Placement, Unplacement, Execute };
    Phase phase = Phase::None;
    double sampleMs=200, stableMs=800, smallMove=0.06, targetError=0.35,
           targetFreshMs=600, placementTimeoutMs=6000, unplacementMs=1000;
    bool allowTimeout=false, wasTargetOk=false;
    double phaseAt=0, stableAt=0, sampledAt=0, sampleX=0, sampleY=0;
    int identity=-1;
    void reset() { phase=Phase::None; identity=-1; }
    void enter(Phase p, double now, double x, double y) {
        phase=p; phaseAt=stableAt=sampledAt=now; sampleX=x; sampleY=y; wasTargetOk=false;
    }
    Phase step(double now, int id, bool active, bool blocked, bool ours,
               double x, double y, bool valid, double error, double targetAt) {
        if (!active) { reset(); return phase; }
        if (identity!=id) { identity=id; enter(Phase::WaitResume,now,x,y); }
        if (blocked) { enter(Phase::WaitResume,now,x,y); return phase; }
        // Resynchronize when joining after STOP: do not wait forever for a missed packet.
        if (phase==Phase::None || phase==Phase::WaitResume) enter(Phase::Placement,now,x,y);
        else if (phase==Phase::Placement) {
            const bool ok=valid && std::isfinite(error) && error<=targetError &&
                targetAt>=phaseAt && now>=targetAt && now-targetAt<=targetFreshMs &&
                std::isfinite(x) && std::isfinite(y);
            if(!ok || !wasTargetOk) stableAt=now;
            wasTargetOk=ok;
            if(now-sampledAt>=sampleMs) {
                if(!ok || std::hypot(x-sampleX,y-sampleY)>smallMove) stableAt=now;
                sampleX=x; sampleY=y; sampledAt=now;
            }
            if(ours && ((ok && now-stableAt>=stableMs) || (allowTimeout && now-phaseAt>=placementTimeoutMs)))
                enter(Phase::Unplacement,now,x,y);
        } else if (phase==Phase::Unplacement && now-phaseAt>=unplacementMs) enter(Phase::Execute,now,x,y);
        return phase;
    }
    const char *name() const {
        switch(phase) {
            case Phase::WaitResume:return "WAIT_RESUME";
            case Phase::Placement:return "PLACEMENT";
            case Phase::Unplacement:return "UNPLACEMENT";
            case Phase::Execute:return "EXECUTE";
            default:return "NONE";
        }
    }
};

// Booster kickoff policy with strict authoritative-stop precedence and fresh-sample counting.
struct KickoffPolicy {
    bool pending=false, released=false, initialized=false, seenInside=false;
    double whistleAt=0, protectUntil=0, originX=0, originY=0, filteredX=0, filteredY=0;
    int moved=0, outside=0, outsideAfterInside=0;
    int64_t lastBallStamp=-1;
    void reset() { *this=KickoffPolicy{}; }
    bool step(double now, int state, bool blocked, bool own, bool ordinary, bool whistle,
              bool seen, int64_t stamp, double bx, double by, double range, double fieldRadius,
              double centerRadius) {
        if(blocked || state!=2) { reset(); return state==3 && !blocked; }
        if(own) {
            pending=false;
            if(whistle && protectUntil==0) protectUntil=now+12000;
            return protectUntil>now;
        }
        if(!ordinary) { reset(); return false; }
        if(released) return true;
        if(whistle && !pending) { pending=true; whistleAt=now; }
        if(!seen) moved=outside=outsideAfterInside=0;
        if(seen && std::isfinite(bx) && std::isfinite(by) && std::isfinite(fieldRadius) &&
            std::isfinite(range) && range>=0 && stamp!=lastBallStamp) {
            lastBallStamp=stamp;
            if(!initialized) { originX=filteredX=bx; originY=filteredY=by; initialized=true; }
            else if(std::hypot(bx-filteredX,by-filteredY)<=1.0) {
                filteredX=0.2*bx+0.8*filteredX; filteredY=0.2*by+0.8*filteredY;
                moved=std::hypot(filteredX-originX,filteredY-originY)>std::max(0.3,range*0.15) ? moved+1 : 0;
            } else moved=0;
            if(fieldRadius<=centerRadius) { seenInside=true; outside=outsideAfterInside=0; }
            else { ++outside; if(seenInside) ++outsideAfterInside; }
        }
        released=moved>=3 || outside>=3 || outsideAfterInside>=2 || (pending && now-whistleAt>=10000);
        return released;
    }
};
} // namespace kura_match
