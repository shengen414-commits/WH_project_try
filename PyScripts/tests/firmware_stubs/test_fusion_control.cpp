#include <cassert>
#include <cmath>
#include "fusion_control.h"
#include "fusion_speed_control.h"

using VisionUpdate=FusionControl::VisionUpdate;

void testReacquisition() {
    FusionControl fusion;
    assert(fusion.configure({.012f,.25f,0,.001f,.30f}));
    const FusionControl::Line centered={true,1,3.5f};
    const auto update=[&](uint32_t t) {return fusion.update(t,0,0,.01f,centered,.8f);};
    update(10);
    update(20);
    assert(fusion.vision(20,15,.07f,0,.9f)==VisionUpdate::Pending);
    auto initial=update(30);
    assert(!initial.routeValid && initial.cameraConfirming && initial.angle==0);
    assert(fusion.vision(30,25,-.04f,0,.9f)==VisionUpdate::Pending); // Disagrees with first candidate.
    assert(!update(40).routeValid);
    assert(fusion.vision(40,35,-.035f,0,.9f)==VisionUpdate::Accepted);
    const auto tracked=update(50);
    assert(tracked.routeValid && tracked.cameraFresh && tracked.lineUsable && !tracked.degraded);
    assert(tracked.angle>0);

    const auto repeated=update(60);
    assert(std::fabs(repeated.angle-tracked.angle)<1e-6f);
    const auto newScan=fusion.update(70,0,0,.01f,{true,2,3.5f},.8f);
    assert(newScan.angle<tracked.angle);
    assert(fusion.vision(70,65,.30f,0,.9f)==VisionUpdate::Rejected); // A single jump while tracking.

    for (uint32_t t=80;t<200;t+=10) update(t);
    const auto degraded=update(200);
    assert(degraded.routeValid && degraded.degraded && !degraded.cameraFresh);
    assert(degraded.targetSpeed<=.25f);
    assert(fusion.vision(200,195,.22f,0,.9f)==VisionUpdate::Pending);
    const auto pending=update(210);
    assert(pending.cameraConfirming && pending.degraded);
    assert(std::fabs(pending.angle-degraded.angle)<1e-6f); // The candidate never touched active steering.
    assert(fusion.vision(210,205,-.035f,0,.9f)==VisionUpdate::Pending);
    assert(fusion.vision(210,205,-.035f,0,.9f)==VisionUpdate::Rejected);
    update(220);
    assert(fusion.vision(220,215,-.038f,0,.9f)==VisionUpdate::Accepted);
    assert(!update(230).degraded);
    assert(!fusion.update(380,0,0,.01f,{false,3,0},.8f).routeValid);
}

void testSpeedControl() {
    FusionSpeedControl speed;
    auto result=speed.update(10,.01f,.8f,0);
    assert(result.setpointMps>0 && result.setpointMps<.01f && result.pwm==1500);
    for (uint32_t t=20;t<=5500;t+=10)
        result=speed.update(t,.01f,.8f,.04f);
    assert(result.pwm==1640 && !result.noMotion);
    result=speed.update(5510,.01f,.25f,.8f);
    assert(result.setpointMps==.25f && result.pwm==1500);
    result=speed.update(5520,.01f,.25f,.25f);
    assert(result.pwm==1551); // No integral debt from the earlier saturation.
    result=speed.update(5530,.01f,0,.25f);
    assert(result.setpointMps==0 && result.pwm==1500);
    for (uint32_t t=5540;t<=6600;t+=10) {
        result=speed.update(t,.01f,.4f,0);
        if(result.noMotion) break;
    }
    assert(result.noMotion && result.pwm==1500);
}

int main() {
    testReacquisition();
    testSpeedControl();
}
