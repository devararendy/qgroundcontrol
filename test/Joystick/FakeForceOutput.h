#pragma once

#include <atomic>
#include <memory>

#include "ForceOutput.h"

/// A steering wheel that turns when it is pushed. The test and the wheel share its state, since the wheel is owned by
/// ForceFeedback and used from its thread.
class FakeForceOutput : public ForceOutput
{
public:
    struct Wheel
    {
        std::atomic<float> position = 0.F;
        std::atomic<float> force = 0.F;
        std::atomic<float> travelPerForce = 0.F;  ///< Position change of one force update, 0: held in place
        std::atomic_bool running = false;
        std::atomic_bool failing = false;
    };

    explicit FakeForceOutput(std::shared_ptr<Wheel> wheel)
        : _wheel(std::move(wheel))
    {}

    float axisPosition(int /*axis*/) override { return _wheel->position; }

    bool start(std::chrono::milliseconds /*maxDuration*/) override
    {
        _wheel->running = true;
        return !_wheel->failing;
    }

    bool extend() override { return !_wheel->failing; }

    bool setForce(float force) override
    {
        _wheel->force = force;
        _wheel->position = _wheel->position + (force * _wheel->travelPerForce);
        return !_wheel->failing;
    }

    void stop() override
    {
        _wheel->force = 0.F;
        _wheel->running = false;
    }

private:
    std::shared_ptr<Wheel> _wheel;
};
