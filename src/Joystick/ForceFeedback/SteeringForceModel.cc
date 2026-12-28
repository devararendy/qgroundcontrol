#include "SteeringForceModel.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace {

constexpr float kFadeSeconds = 0.5F;
constexpr float kTelemetrySmoothingSeconds = 0.15F;
constexpr float kWheelSpeedSmoothingSeconds = 0.02F;
constexpr float kCenteringStiffness = 4.F;             // full centering force from a quarter of the way to full lock
constexpr float kFullSpeedCenteringGain = 10.F / 3.F;  // compared with standing still
constexpr float kDampingPerWheelSpeed = 0.3F;
constexpr float kFullLateralAcceleration = 6.F;
constexpr float kFullYawRate = 1.F;
constexpr float kCorneringGain = 2.F;         // compared with centering, to feel the first degrees of a corner
constexpr float kMaxStiffening = 2.F;
constexpr float kHalfTerrainVibration = 3.F;  // m/s^2 above the threshold for half of the strongest shaking
constexpr float kMaxTerrainReserve = 0.5F;
constexpr float kTerrainFrequency = 30.F;

float smoothed(float current, float target, float seconds, float smoothingSeconds)
{
    return current + ((target - current) * std::min(seconds / smoothingSeconds, 1.F));
}

}  // namespace

float SteeringForceModel::update(const Settings& settings, const SteeringTelemetry::State& telemetry, float position, float seconds)
{
    if (seconds <= 0.F) {
        return 0.F;
    }

    const float wheelSpeed = _hasPreviousPosition ? ((position - _previousPosition) / seconds) : 0.F;
    _wheelSpeed = smoothed(_wheelSpeed, wheelSpeed, seconds, kWheelSpeedSmoothingSeconds);
    _previousPosition = position;
    _hasPreviousPosition = true;

    // Keep the last telemetry while fading out, so losing the vehicle does not change the feel abruptly
    if (telemetry.connected) {
        _speed = smoothed(_speed, telemetry.speed, seconds, kTelemetrySmoothingSeconds);
        // Slow and small vehicles turn quickly with little lateral acceleration, and the speed is unknown without GPS
        const float turning = std::max(telemetry.lateralAcceleration / kFullLateralAcceleration, telemetry.yawRate / kFullYawRate);
        _cornering = smoothed(_cornering, std::clamp(turning, 0.F, 1.F), seconds, kTelemetrySmoothingSeconds);
        _vibration = smoothed(_vibration, telemetry.vibration, seconds, kTelemetrySmoothingSeconds);
    }
    const float fadeStep = seconds / kFadeSeconds;
    _fade = std::clamp(_fade + (telemetry.connected ? fadeStep : -fadeStep), 0.F, 1.F);

    const float speedShare = std::clamp(_speed / std::max(settings.fullSpeed, 0.1F), 0.F, 1.F);
    const float centering = std::min(settings.centering * std::lerp(1.F, kFullSpeedCenteringGain, speedShare), 1.F);
    const float cornering = settings.cornering * kCorneringGain * _cornering;
    // Limited, because a steeper force around the center would make the wheel swing
    const float stiffening = std::min(centering + cornering, kMaxStiffening);
    const float towardsCenter = -std::clamp(position * kCenteringStiffness, -1.F, 1.F);
    const float damping = -settings.damping * kDampingPerWheelSpeed * _wheelSpeed;

    _phase = std::fmod(_phase + (seconds * kTerrainFrequency), 1.F);
    // Levels off, because a small car on gravel vibrates far less than a large vehicle on a road
    const float vibration = std::max(_vibration - settings.terrainThreshold, 0.F);
    const float shaking = settings.terrain * (vibration / (vibration + kHalfTerrainVibration));
    const float terrain = shaking * std::sin(2.F * std::numbers::pi_v<float> * _phase);

    // Leave room for the shaking, which would otherwise disappear while the wheel is turned
    const float steadyLimit = 1.F - std::min(shaking, kMaxTerrainReserve);
    const float steady = std::clamp((towardsCenter * stiffening) + damping, -steadyLimit, steadyLimit);
    const float force = std::clamp(steady + terrain, -1.F, 1.F);
    return force * std::clamp(settings.strength, 0.F, 1.F) * _fade;
}
