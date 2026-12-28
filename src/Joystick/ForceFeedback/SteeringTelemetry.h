#pragma once

#include <chrono>
#include <optional>

#include "MAVLinkLib.h"

/// Turns common MAVLink messages into what a driver would feel, without depending on the autopilot or its sensors:
/// every quantity has a fallback, and one that stops arriving drops out.
class SteeringTelemetry
{
public:
    using TimePoint = std::chrono::steady_clock::time_point;

    struct State
    {
        bool connected = false;           ///< false: nothing arrived recently
        float speed = 0.F;                ///< m/s
        float lateralAcceleration = 0.F;  ///< m/s^2, always positive
        float yawRate = 0.F;              ///< rad/s, always positive
        float vibration = 0.F;            ///< m/s^2
    };

    void update(const mavlink_message_t& message, TimePoint now);

    [[nodiscard]] State state(TimePoint now) const;

private:
    struct Sample
    {
        float value = 0.F;
        TimePoint time;
    };

    static std::optional<float> _recent(const std::optional<Sample>& sample, TimePoint now);
    void _updateAcceleration(float lateral, float vertical, TimePoint now);

    std::optional<TimePoint> _lastMessage;
    std::optional<Sample> _speed;
    std::optional<Sample> _yawRate;
    std::optional<Sample> _vibration;
    std::optional<Sample> _lateralAcceleration;
    std::optional<Sample> _verticalAccelerationMean;
    std::optional<Sample> _verticalAccelerationVariance;
};
