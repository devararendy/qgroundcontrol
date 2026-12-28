#pragma once

#include "SteeringTelemetry.h"

/// Computes the force on the steering wheel from its position and the vehicle's telemetry.
/// Telemetry arrives late, so it only changes how strongly the wheel centres and shakes, never which way it is pushed:
/// a delayed push would turn the wheel, and through it the vehicle, back and forth.
class SteeringForceModel
{
public:
    /// Shares are 0 to 1
    struct Settings
    {
        float strength = 0.F;  ///< Limit for the sum of all effects, as a share of the wheel's full force
        float centering = 0.F;
        float damping = 0.F;
        float cornering = 0.F;
        float terrain = 0.F;
        float fullSpeed = 1.F;         ///< m/s at which centering is strongest
        float terrainThreshold = 0.F;  ///< m/s^2 of vibration to ignore, such as the motor's
    };

    /// @param position Steering wheel position, -1 to 1
    /// @param seconds Time since the previous call
    /// @return Force towards positive positions, -1 to 1 of the wheel's full force
    [[nodiscard]] float update(const Settings& settings, const SteeringTelemetry::State& telemetry, float position, float seconds);

private:
    float _previousPosition = 0.F;
    bool _hasPreviousPosition = false;
    float _wheelSpeed = 0.F;
    float _speed = 0.F;
    float _cornering = 0.F;
    float _vibration = 0.F;
    float _phase = 0.F;
    float _fade = 0.F;
};
