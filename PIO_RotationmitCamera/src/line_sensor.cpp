#include "line_sensor.h"
#include "line_position.h"
#include "steering_control.h"
#include "imu_sensor.h"
#include <driver/gpio.h>

namespace {
bool enabled = false;
bool scanning = false;
bool frameReady = false;
uint8_t channel = 0;
uint8_t pendingMask = 0;
uint32_t selectedAtUs = 0;
uint32_t scanStartedAtUs = 0;
uint32_t nextSequence = 0;
LineSensorFrame latest = {};
bool haveFilterHistory = false;
uint8_t previousHits = 0;
uint8_t olderHits = 0;
uint32_t previousScanAtUs = 0;
bool haveSaturation = false;
uint32_t lastSaturationAtUs = 0;

bool pinsValid() {
    const uint8_t pins[] = {LineSensorConfig::AD2_PIN, LineSensorConfig::AD1_PIN,
                            LineSensorConfig::AD0_PIN, LineSensorConfig::OUT_PIN};
    for (uint8_t i = 0; i < 4; ++i) {
        if (!GPIO_IS_VALID_GPIO(pins[i])) return false;
        if (i < 3 && !GPIO_IS_VALID_OUTPUT_GPIO(pins[i])) return false;
        // Current project: UART0, encoder, steering, ESC and RC input are reserved.
        if (pins[i] == 1 || pins[i] == 3 || pins[i] == 25 || pins[i] == 26 ||
            pins[i] == SteeringConfig::PIN || pins[i] == 14 || pins[i] == 27 ||
            pins[i] == MPU6050Config::SDA_PIN || pins[i] == MPU6050Config::SCL_PIN ||
            pins[i] == MPU6050Config::AD0_PIN || pins[i] == MPU6050Config::INT_PIN ||
            (pins[i] >= 6 && pins[i] <= 11))
            return false;
        for (uint8_t j = 0; j < i; ++j)
            if (pins[i] == pins[j]) return false;
    }
    return true;
}

void selectChannel(uint8_t value) {
    digitalWrite(LineSensorConfig::AD0_PIN, (value >> 0) & 1);
    digitalWrite(LineSensorConfig::AD1_PIN, (value >> 1) & 1);
    digitalWrite(LineSensorConfig::AD2_PIN, (value >> 2) & 1);
    selectedAtUs = micros();
}

uint8_t filterLineHits(uint8_t hits, uint32_t nowUs) {
    const bool freshHistory = haveFilterHistory &&
        uint32_t(nowUs - previousScanAtUs) <= 2 * LineSensorConfig::SCAN_INTERVAL_US;
    if (hits == LineSensorConfig::ENABLED_LINE_MASK) {
        const bool repeated = haveSaturation &&
            uint32_t(nowUs - lastSaturationAtUs) <= 3 * LineSensorConfig::SCAN_INTERVAL_US;
        haveSaturation = true;
        lastSaturationAtUs = nowUs;
        // Ignore one seam spike only when the preceding raw scan supports a valid line.
        const bool isolated = !repeated && freshHistory &&
            previousHits == latest.lineMask && estimateLinePosition(latest).valid();
        // Let the next scan speak for itself. A real loss after the spike must not be held.
        haveFilterHistory = false;
        return isolated ? latest.lineMask : hits;
    }
    if (!freshHistory) {
        previousHits = olderHits = hits;
        haveFilterHistory = true;
    }
    // A bit must appear in two of the last three scans to survive an isolated flicker.
    const uint8_t voted = (hits & previousHits) | (hits & olderHits) | (previousHits & olderHits);
    olderHits = previousHits;
    previousHits = hits;
    previousScanAtUs = nowUs;
    return voted;
}
}

bool initLineSensor() {
    enabled = false;
    scanning = false;
    frameReady = false;
    haveFilterHistory = false;
    haveSaturation = false;
    nextSequence = 0;
    latest = {};
    if (!pinsValid()) return false;

    pinMode(LineSensorConfig::AD0_PIN, OUTPUT);
    pinMode(LineSensorConfig::AD1_PIN, OUTPUT);
    pinMode(LineSensorConfig::AD2_PIN, OUTPUT);
    // GPIO34 has no internal pull-up/down; module must provide a defined level.
    pinMode(LineSensorConfig::OUT_PIN, INPUT);
    pendingMask = 0;
    channel = 0;
    scanStartedAtUs = micros();
    selectChannel(channel);
    scanning = true;
    enabled = true;
    return true;
}

void updateLineSensor() {
    if (!enabled) return;
    const uint32_t now = micros();
    if (!scanning) {
        if (uint32_t(now - scanStartedAtUs) < LineSensorConfig::SCAN_INTERVAL_US)
            return;
        scanStartedAtUs = now;
        pendingMask = 0;
        channel = 0;
        selectChannel(channel);
        scanning = true;
        return;
    }
    if (uint32_t(now - selectedAtUs) < LineSensorConfig::SETTLE_US) return;
    if (digitalRead(LineSensorConfig::OUT_PIN) == HIGH)
        pendingMask |= uint8_t(1U << channel);

    if (++channel < 8) {
        selectChannel(channel);
        return;
    }
    const uint8_t hits = LineSensorConfig::LINE_LEVEL == HIGH ? pendingMask : uint8_t(~pendingMask);
    const uint8_t filteredHits = filterLineHits(hits & LineSensorConfig::ENABLED_LINE_MASK, now);
    latest = {nextSequence++, uint32_t(millis()), pendingMask, filteredHits};
    frameReady = true;
    scanning = false;
}

bool readLineSensorFrame(LineSensorFrame &frame) {
    if (!enabled || !frameReady) return false;
    frame = latest;
    return true;
}
