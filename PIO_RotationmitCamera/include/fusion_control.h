#pragma once

#include <cmath>
#include <cstdint>

// Straight-path controller, in rear-axle coordinates (X forward, Y left).
// One owner calls it at the ESP32 control cadence. No allocation or I/O.
class FusionControl {
public:
    static constexpr float maxSpeed() { return .8f; }
    struct Geometry { float pitch, lineX, lineY, metresPerCount, wheelbase; };
    struct Line { bool valid; uint32_t sequence; float centerChannel; };
    enum class VisionUpdate { Rejected, Pending, Accepted };
    struct Output {
        float angle, speed, targetSpeed;
        bool routeValid, degraded;
        bool cameraFresh, lineUsable, cameraConfirming;
        float lateralError, headingError;
    };

    bool configure(Geometry g) {
        if (!between(g.pitch,.001f,.1f) || !between(g.lineX,-2,3) ||
            !between(g.lineY,-1,1) || !between(std::fabs(g.metresPerCount),1e-7f,.02f) ||
            !between(g.wheelbase,.05f,1)) return false;
        geometry = g;
        configured = true;
        return true;
    }

    VisionUpdate vision(uint32_t now, uint32_t stamp, float lateral, float heading, float confidence) {
        const uint32_t age = now - stamp;
        if (age > visionMaxAge || (haveSeenVision && int32_t(stamp - lastVisionStamp) <= 0) ||
            !between(lateral,-.5f,.5f) || !between(heading,-.35f,.35f) ||
            !between(confidence,.6f,1.f) || !historySize) return VisionUpdate::Rejected;

        Pose exposure{};
        if (!poseAt(stamp,exposure)) return VisionUpdate::Rejected;
        haveSeenVision=true;
        lastVisionStamp=stamp;
        const CameraLine sample={exposure,lateral,heading};
        const Errors aligned=atLatestPose(sample);
        const bool recovering=!haveVision || now-visionAt>visionMaxAge;
        if (recovering) {
            if (!pendingVision || stamp-pending.pose.at>visionMaxAge ||
                !agrees(aligned,atLatestPose(pending),.08f,.20f)) {
                // A first observation only establishes a candidate. While
                // waiting for confirmation, keep the live state untouched.
                pending=sample;
                pendingVision=true;
                return VisionUpdate::Pending;
            }
        } else if (!agrees(aligned,{errorY,errorHeading},.15f,.30f)) {
            return VisionUpdate::Rejected;
        }

        const float weight=recovering ? (haveVision ? .50f : .65f) : .25f+.3f*confidence;
        errorY+=weight*(aligned.lateral-errorY);
        errorHeading+=weight*(aligned.heading-errorHeading);
        visionAt=stamp;
        haveVision=true;
        pendingVision=false;
        return VisionUpdate::Accepted;
    }

private:
    struct Pose { uint32_t at; float x,y,yaw; };
    struct CameraLine { Pose pose; float lateral,heading; };
    struct Errors { float lateral,heading; };

    bool poseAt(uint32_t stamp, Pose& result) const {
        const Pose* later=nullptr;
        for (unsigned i = 0; i < historySize; ++i) {
            const Pose& candidate = history[(next + historyCapacity - 1 - i) % historyCapacity];
            if (int32_t(stamp-candidate.at)>=0) {
                result=candidate;
                result.at=stamp;
                if (later && later->at!=candidate.at) {
                    const float part=float(stamp-candidate.at)/float(later->at-candidate.at);
                    result.x+=part*(later->x-candidate.x);
                    result.y+=part*(later->y-candidate.y);
                    result.yaw+=part*(later->yaw-candidate.yaw);
                }
                return true;
            }
            later=&candidate;
        }
        return false;
    }

    Errors atLatestPose(CameraLine line) const {
        const float yawToPath=line.heading-line.pose.yaw;
        return {line.lateral+std::sin(yawToPath)*(pose.x-line.pose.x)
                            +std::cos(yawToPath)*(pose.y-line.pose.y),
                line.heading+pose.yaw-line.pose.yaw};
    }

    static bool agrees(Errors a, Errors b, float lateralLimit, float headingLimit) {
        return std::fabs(a.lateral-b.lateral)<=lateralLimit && std::fabs(a.heading-b.heading)<=headingLimit;
    }

public:
    Output update(uint32_t at, int32_t count, float yawRate, float dt, Line line,
                  float requestedSpeed) {
        if (!configured) return {};
        if (haveCount) {
            const int32_t delta = int32_t(uint32_t(count) - uint32_t(previousCount));
            const float measured = delta * geometry.metresPerCount / dt;
            velocity += (dt/(.035f+dt))*(measured-velocity);
        }
        previousCount = count;
        haveCount = true;
        const float dyaw = yawRate*dt;
        const float distance = velocity*dt;
        pose.x += distance*std::cos(pose.yaw+dyaw*.5f);
        pose.y += distance*std::sin(pose.yaw+dyaw*.5f);
        pose.yaw += dyaw;
        pose.at = at;
        history[next] = pose;
        next = (next + 1) % historyCapacity;
        if (historySize < historyCapacity) ++historySize;
        errorY += distance*std::sin(errorHeading+dyaw*.5f);
        errorHeading = std::remainder(errorHeading+dyaw,6.2831853f);
        const bool cameraFresh = haveVision && at-visionAt<=visionMaxAge;
        bool lineValid=line.valid && between(line.centerChannel,0,7);
        if (lineValid) {
            const bool newScan=!haveLineSequence || lastLineSequence!=line.sequence;
            haveLineSequence=true;
            lastLineSequence=line.sequence;
            const float observedY = (line.centerChannel-3.5f)*geometry.pitch - geometry.lineY
                                    - geometry.lineX*std::tan(clamp(errorHeading,-.45f,.45f));
            if (cameraFresh && std::fabs(observedY-errorY)>.12f) lineValid = false;
            else if (newScan) errorY += (cameraFresh ? .22f : .45f)*(observedY-errorY);
        }
        const bool valid = (cameraFresh || (everTracked && lineValid && at-visionAt<=500)) &&
                           std::fabs(errorHeading)<.45f && std::fabs(errorY)<.25f;
        everTracked = everTracked || (valid && cameraFresh && lineValid);
        const bool degraded = !(cameraFresh && lineValid);
        const float qualityLimit = degraded ? .25f : maxSpeed();
        const float limit = clamp(qualityLimit - 2.f*std::fabs(errorY) - .5f*std::fabs(errorHeading),0,qualityLimit);
        const float targetSpeed = valid ? clamp(requestedSpeed,0,limit) : 0;
        // Outer loop chooses a yaw demand. The local gyro damps deviation
        // from that demand. Use a bounded speed floor near standstill.
        const float headingForPath = lineValid && !cameraFresh ? 0.f : errorHeading;
        const float yawTarget = clamp(-4.f*errorY-1.7f*headingForPath,-.9f,.9f);
        const float speedFloor = std::fmax(.25f,velocity);
        const float angle = valid ? clamp(std::atan(geometry.wheelbase*yawTarget/speedFloor)
                                      + .12f*(yawTarget-yawRate),-.20f,.20f) : 0.f;
        return {angle,velocity,targetSpeed,valid && everTracked,degraded,cameraFresh,lineValid,
                !cameraFresh && pendingVision && at-pending.pose.at<=visionMaxAge,
                errorY, errorHeading};
    }

private:
    static float clamp(float v,float lo,float hi) { return v<lo?lo:v>hi?hi:v; }
    static bool between(float v,float lo,float hi) { return std::isfinite(v)&&lo<=v&&v<=hi; }
    static constexpr unsigned historyCapacity = 24;
    static constexpr uint32_t visionMaxAge=150;
    Pose history[historyCapacity] = {}, pose = {};
    Geometry geometry = {};
    CameraLine pending = {};
    unsigned historySize=0,next=0;
    uint32_t visionAt=0,lastVisionStamp=0,lastLineSequence=0;
    int32_t previousCount=0;
    float velocity=0,errorY=0,errorHeading=0;
    bool configured=false,haveCount=false,everTracked=false;
    bool haveVision=false,haveSeenVision=false,pendingVision=false,haveLineSequence=false;
};
