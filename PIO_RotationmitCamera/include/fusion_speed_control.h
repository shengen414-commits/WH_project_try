#pragma once

#include <cmath>
#include <cstdint>
#include "feedback_pid.h"

class FusionSpeedControl {
public:
    struct Output {
        float setpointMps;
        int pwm;
        bool noMotion;
    };

    FusionSpeedControl() { feedback.tune(85,18,0); }

    void reset() {
        setpoint=0;
        monitoringMotion=false;
        feedback.reset();
    }

    Output update(uint32_t now, float dt, float allowedSpeed, float measuredSpeed) {
        if (!std::isfinite(allowedSpeed) || !std::isfinite(measuredSpeed) ||
            !std::isfinite(dt) || dt<=0 || dt>.1f || allowedSpeed<=.02f) {
            reset();
            return {0,neutral,false};
        }

        // Rising operator requests take effect gradually. A lower route/quality
        // limit applies in this same control iteration.
        if (allowedSpeed < setpoint) {
            setpoint=allowedSpeed;
            feedback.reset();
        } else {
            setpoint=std::fmin(allowedSpeed,setpoint+.6f*dt);
        }

        if (setpoint<=.02f || measuredSpeed>setpoint+.08f) {
            feedback.reset();
            monitoringMotion=false;
            return {setpoint,neutral,false};
        }

        // Compute in PWM offsets. FeedbackPID only integrates if the update
        // is within the output bounds or brings a saturated output back inside.
        const float correction=feedback.compute(setpoint,measuredSpeed,dt,
                                                 neutral-driveBias,maxPwm-driveBias,true);
        const int pwm=static_cast<int>(std::lround(driveBias+correction));
        if (pwm>1550 && measuredSpeed<.03f) {
            if (!monitoringMotion) {
                monitoringMotion=true;
                motionStarted=now;
            }
            if (now-motionStarted>=1000) {
                reset();
                return {0,neutral,true};
            }
        } else monitoringMotion=false;
        return {setpoint,pwm,false};
    }

private:
    enum { neutral=1500, driveBias=1551, maxPwm=1640 };
    FeedbackPID feedback;
    float setpoint=0;
    uint32_t motionStarted=0;
    bool monitoringMotion=false;
};
