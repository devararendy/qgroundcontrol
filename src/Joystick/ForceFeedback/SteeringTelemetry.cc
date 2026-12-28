#include "SteeringTelemetry.h"

#include <cmath>

using namespace std::chrono_literals;

namespace {

// Autopilots stream some of these messages only twice a second by default
constexpr auto kSampleLifetime = 1500ms;
constexpr float kMilliG = 0.00980665F;
constexpr float kMinKnownSpeed = 0.1F;
constexpr float kVarianceSmoothing = 0.2F;

}  // namespace

void SteeringTelemetry::update(const mavlink_message_t& message, TimePoint now)
{
    _lastMessage = now;

    switch (message.msgid) {
    case MAVLINK_MSG_ID_VFR_HUD:
        _speed = Sample{std::abs(mavlink_msg_vfr_hud_get_groundspeed(&message)), now};
        break;
    case MAVLINK_MSG_ID_ATTITUDE:
        _yawRate = Sample{mavlink_msg_attitude_get_yawspeed(&message), now};
        break;
    case MAVLINK_MSG_ID_ATTITUDE_QUATERNION:
        _yawRate = Sample{mavlink_msg_attitude_quaternion_get_yawspeed(&message), now};
        break;
    case MAVLINK_MSG_ID_VIBRATION:
        // Only the third value is acceleration on both ArduPilot and PX4, and it is the one that terrain shakes
        _vibration = Sample{mavlink_msg_vibration_get_vibration_z(&message), now};
        break;
    case MAVLINK_MSG_ID_HIGHRES_IMU:
        _updateAcceleration(mavlink_msg_highres_imu_get_yacc(&message), mavlink_msg_highres_imu_get_zacc(&message), now);
        break;
    case MAVLINK_MSG_ID_SCALED_IMU:
        _updateAcceleration(static_cast<float>(mavlink_msg_scaled_imu_get_yacc(&message)) * kMilliG, static_cast<float>(mavlink_msg_scaled_imu_get_zacc(&message)) * kMilliG, now);
        break;
    default:
        break;
    }
}

SteeringTelemetry::State SteeringTelemetry::state(TimePoint now) const
{
    State state;
    state.connected = _lastMessage && ((now - *_lastMessage) <= kSampleLifetime);
    if (!state.connected) {
        return state;
    }

    state.speed = _recent(_speed, now).value_or(0.F);
    const std::optional<float> yawRate = _recent(_yawRate, now);
    state.yawRate = std::abs(yawRate.value_or(0.F));
    if (yawRate && (state.speed >= kMinKnownSpeed)) {
        // Unlike the accelerometer, this does not mistake a side slope for a corner
        state.lateralAcceleration = std::abs(*yawRate * state.speed);
    } else {
        state.lateralAcceleration = std::abs(_recent(_lateralAcceleration, now).value_or(0.F));
    }
    state.vibration = _recent(_vibration, now).value_or(std::sqrt(_recent(_verticalAccelerationVariance, now).value_or(0.F)));
    return state;
}

std::optional<float> SteeringTelemetry::_recent(const std::optional<Sample>& sample, TimePoint now)
{
    if (!sample || !std::isfinite(sample->value) || ((now - sample->time) > kSampleLifetime)) {
        return std::nullopt;
    }
    return sample->value;
}

void SteeringTelemetry::_updateAcceleration(float lateral, float vertical, TimePoint now)
{
    if (!std::isfinite(lateral) || !std::isfinite(vertical)) {
        return;
    }
    _lateralAcceleration = Sample{lateral, now};

    const float mean = _recent(_verticalAccelerationMean, now).value_or(vertical);
    const float variance = _recent(_verticalAccelerationVariance, now).value_or(0.F);
    const float difference = vertical - mean;
    _verticalAccelerationMean = Sample{mean + (kVarianceSmoothing * difference), now};
    _verticalAccelerationVariance = Sample{(1.F - kVarianceSmoothing) * (variance + (kVarianceSmoothing * difference * difference)), now};
}
