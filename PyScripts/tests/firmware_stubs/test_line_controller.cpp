#include <cassert>
#include <cmath>
#include <limits>
#include "line_position.h"
#include "line_controller.h"

unsigned long clockUs = 0;
uint8_t groundMask = 0;
unsigned long millis() { return clockUs / 1000; }
unsigned long micros() { return clockUs; }
int digitalRead(int pin) {
    assert(pin == LineSensorConfig::OUT_PIN);
    const int address = fakePinLevels()[LineSensorConfig::AD0_PIN] |
                        (fakePinLevels()[LineSensorConfig::AD1_PIN] << 1) |
                        (fakePinLevels()[LineSensorConfig::AD2_PIN] << 2);
    return (groundMask >> address) & 1;
}

LineSensorFrame scan(uint8_t mask, bool first = false) {
    groundMask = mask;
    if (!first) { clockUs += LineSensorConfig::SCAN_INTERVAL_US; updateLineSensor(); }
    for (int i = 0; i < 8; ++i) { clockUs += LineSensorConfig::SETTLE_US; updateLineSensor(); }
    LineSensorFrame frame;
    assert(readLineSensorFrame(frame));
    return frame;
}

int main() {
    auto position = estimateLinePosition({10, 123, 0x18, 0x18});
    assert(position.valid() && position.normalizedError == 0);
    assert(position.sequence == 10 && position.sampleTimeMs == 123);
    assert(position.activeCount == 2 && position.centerChannel == 3.5f);
    assert(estimateLinePosition({0, 0, 1, 1}).normalizedError == -1);
    assert(estimateLinePosition({0, 0, 128, 128}).normalizedError == 1);
    assert(estimateLinePosition({0, 0, 0, 0}).status == LinePositionStatus::Lost);
    assert(estimateLinePosition({0, 0, 255, 255}).status == LinePositionStatus::AllActive);
    assert(estimateLinePosition({0, 0, 0x81, 0x81}).status == LinePositionStatus::MultipleSegments);
    const auto wideCenter = estimateLinePosition({0, 0, 0x3c, 0x3c});
    assert(wideCenter.valid() && wideCenter.activeCount == 4 && wideCenter.normalizedError == 0);
    assert(estimateLinePosition({0, 0, 0x1e, 0x1e}).normalizedError < 0);
    assert(estimateLinePosition({0, 0, 0x78, 0x78}).normalizedError > 0);
    assert(estimateLinePosition({0, 0, 0x3e, 0x3e}).centerChannel == 3.0f);
    assert(estimateLinePosition({0, 0, 0x7c, 0x7c}).centerChannel == 4.0f);
    assert(estimateLinePosition({0, 0, 0x7e, 0x7e}).status == LinePositionStatus::TooWide);
    for (int mask=0;mask<256;++mask) {
        int count=0;for(int bit=0;bit<8;++bit)if(mask&(1<<bit))++count;
        int stripped=mask; while(stripped && !(stripped&1)) stripped>>=1;
        const bool expected=count>=1 && count<=5 && (stripped&(stripped+1))==0;
        assert(estimateLinePosition({0,0,(uint8_t)mask,(uint8_t)mask}).compliant()==(expected || mask==0));
        assert(estimateLinePosition({0,0,(uint8_t)mask,(uint8_t)mask}).valid()==expected);
    }

    BasicLineController basic;
    LineControlContext context = {.01f, -50, 50, false};
    float output = 999;
    // The estimator is independent of control direction. The coordinator passes
    // -normalizedError to request the user-specified opposite response.
    assert(basic.compute(-estimateLinePosition({0, 0, 1, 1}).normalizedError, context, output));
    assert(output == 40);
    assert(basic.compute(-estimateLinePosition({0, 0, 128, 128}).normalizedError, context, output));
    assert(output == -40);
    assert(basic.compute(0, context, output) && output == 0);
    assert(basic.compute(.20f, context, output) && output == 0); // Entry deadband.
    assert(basic.compute(.3f, context, output) && output == 40);
    assert(basic.compute(.20f, context, output) && output == 40); // Hysteresis avoids chatter.
    assert(basic.compute(.15f, context, output) && output == 0);
    assert(basic.compute(-.20f, context, output) && output == 0);
    assert(basic.compute(-.3f, context, output) && output == -40);
    basic.reset();
    assert(basic.compute(-.20f, context, output) && output == 0);
    assert(basic.compute(1, {.01f, -20, 25, false}, output) && output == 25);
    assert(!basic.tune(40, .1f, .2f));
    assert(!basic.tune(0, .22f, .16f));
    assert(basic.tune(45, .3f, .15f));
    assert(basic.compute(-1, context, output) && output == -45);
    assert(!basic.compute(std::numeric_limits<float>::quiet_NaN(), context, output) && output == 0);
    assert(!basic.compute(1, {0, -50, 50, false}, output));
    ProportionalLineController proportional;
    assert(proportional.compute(1,{.01f,-500,500,false},output) && output==400);
    assert(proportional.compute(-1,{.01f,-500,500,false},output) && output==-400);
    assert(proportional.compute(1,{.01f,-300,300,false},output) && output==300); // Preserve actuator limits.
    assert(proportional.compute(0,context,output) && output==0);
    assert(proportional.compute(1.f/7,context,output) && output>0);
    assert(proportional.compute(-1.f/7,context,output) && output<0);
    assert(proportional.tune(500,500,.16f,600));
    assert(proportional.compute(-1,{.01f,-500,500,false},output) && output==-500);
    assert(proportional.compute(.143f,context,output) && output==0);
    assert(proportional.tune(200,100,.16f,600));
    assert(proportional.compute(-1,{.01f,-300,300,false},output) && output==-100);
    assert(proportional.compute(.5f,{.01f,-300,300,false},output) && output>75 && output<85);
    assert(!proportional.tune(501,100,.16f,600));
    assert(!proportional.tune(100,100,.4f,600));

    PIDLineController pid;
    assert(pid.tune(20, 0, 0));
    LineController* algorithm = &pid;
    assert(algorithm->compute(0.5f, context, output) && std::fabs(output - 10) < .001f);
    assert(algorithm->compute(-0.5f, context, output) && std::fabs(output + 10) < .001f);
    algorithm = &basic; // Same interface, no sensor or actuator changes required.
    algorithm->reset();
    assert(algorithm->compute(0.5f, context, output) && output == 45);

    // Exercise real multiplexing and active-level conversion, not just fabricated masks.
    assert(initLineSensor());
    LineSensorFrame pending;
    assert(!readLineSensorFrame(pending));
    updateLineSensor();
    assert(!readLineSensorFrame(pending)); // No read before the settling interval.
    const auto center = scan(0x18, true);
    assert(center.rawMask == 0x18 && center.lineMask == 0x18);
    assert(estimateLinePosition(center).normalizedError == 0);
    basic.tune(40, .22f, .16f);
    const auto speck = scan(0x19);
    assert(speck.sequence == center.sequence + 1 && speck.rawMask == 0x19 && speck.lineMask == 0x18);
    assert(scan(0x18).lineMask == 0x18);
    const auto dropout = scan(0);
    assert(dropout.rawMask == 0 && dropout.lineMask == 0x18);
    assert(scan(0x18).lineMask == 0x18);
    assert(scan(0x18).lineMask == 0x18);
    assert(scan(1).lineMask == 0x18);
    const auto left = scan(1);
    assert(left.rawMask == 1 && left.lineMask == 1);
    assert(basic.compute(-estimateLinePosition(left).normalizedError, context, output) && output == 40);
    assert(scan(64).lineMask == 1);
    const auto right = scan(64);
    assert(basic.compute(-estimateLinePosition(right).normalizedError, context, output) && output == -40);
    assert(scan(0).lineMask == 64);
    assert(!estimateLinePosition(scan(0)).valid());
    assert(scan(1).lineMask == 0); // One isolated hit on a bare floor.
    assert(scan(0).lineMask == 0);
    assert(scan(0x18).lineMask == 0);
    assert(scan(0x18).lineMask == 0x18);
    assert(scan(0x3f).lineMask == 0x18); // Isolated extra hits are dropped.
    assert(estimateLinePosition(scan(0x3f)).status == LinePositionStatus::TooWide);
    assert(estimateLinePosition(scan(0x41)).status == LinePositionStatus::TooWide);
    assert(estimateLinePosition(scan(0x41)).status == LinePositionStatus::MultipleSegments);
    assert(estimateLinePosition(scan(0x7f)).status == LinePositionStatus::AllActive);
    assert(scan(0x18).lineMask == 0x18);
    clockUs += 3 * LineSensorConfig::SCAN_INTERVAL_US;
    assert(scan(0x18).lineMask == 0x18);
    const auto seam = scan(0xff);
    assert(seam.rawMask == 0xff && seam.lineMask == 0x18);
    assert(scan(0x30).lineMask == 0x30);
    assert(scan(0x7f).lineMask == 0x7f); // Repeated saturation with CH8 low behaves the same.
    clockUs += 3 * LineSensorConfig::SCAN_INTERVAL_US;
    assert(scan(0x18).lineMask == 0x18);
    assert(scan(0xff).lineMask == 0x18);
    assert(scan(0xff).lineMask == 0x7f); // Sustained saturation fails on the second scan.
    clockUs += 3 * LineSensorConfig::SCAN_INTERVAL_US;
    assert(scan(0x18).lineMask == 0x18);
    assert(scan(0xff).lineMask == 0x18);
    assert(scan(0).lineMask == 0); // The exception doesn't extend a subsequent true loss.
    assert(scan(0x18).lineMask == 0);
    assert(scan(0x18).lineMask == 0x18);
    clockUs += 3 * LineSensorConfig::SCAN_INTERVAL_US;
    assert(scan(0xff).lineMask == 0x7f); // Stale tracking cannot justify a hold.
    assert(scan(0x18).lineMask == 0x18);
    clockUs += 3 * LineSensorConfig::SCAN_INTERVAL_US;
    assert(scan(0).lineMask == 0); // No stale votes after a sampling gap.
    const auto noise = scan(0x80);
    assert(noise.rawMask == 0x80 && noise.lineMask == 0);
    assert(scan(0x80).lineMask == 0);
    assert(scan(0x3c).lineMask == 0);
    assert(scan(0x3c).lineMask == 0x3c);
    for (uint8_t raw : {0xbc, 0x3c, 0xbc, 0xbc, 0x3c}) {
        const auto wide = scan(raw);
        assert(wide.rawMask == raw && wide.lineMask == 0x3c);
        assert(estimateLinePosition(wide).normalizedError == 0);
    }
    scan(0xfc);
    const auto fiveWithX8 = scan(0xfc);
    assert(fiveWithX8.rawMask == 0xfc && fiveWithX8.lineMask == 0x7c);
    assert(estimateLinePosition(fiveWithX8).valid());
}
