#pragma once

#include <chrono>
#include <memory>

/// A single constant force on a steering wheel. Springs, damping and road feel are computed by the caller and sent
/// as a changing constant force, because that is the one effect practically every force feedback wheel supports.
class ForceOutput
{
public:
    virtual ~ForceOutput() = default;

    /// Prefers the operating system's driver, then talks standard USB force feedback (HID PID) directly.
    /// Returns nullptr when the joystick supports neither. Does not move the wheel. Main thread only.
    [[nodiscard]] static std::unique_ptr<ForceOutput> open(int joystickInstanceId);

    /// Position of a joystick axis, -1 to 1. Read directly, since the joystick's own polling is too slow for a spring.
    [[nodiscard]] virtual float axisPosition(int axis) = 0;

    /// Starts at zero force. The wheel ends the effect by itself after maxDuration, so a crash cannot leave it pulling.
    [[nodiscard]] virtual bool start(std::chrono::milliseconds maxDuration) = 0;

    /// Lets a started effect run for its maximum duration again.
    [[nodiscard]] virtual bool extend() = 0;

    /// -1 to 1 of the wheel's full force. Which way a positive force turns differs between wheels and drivers.
    [[nodiscard]] virtual bool setForce(float force) = 0;

    virtual void stop() = 0;
};
