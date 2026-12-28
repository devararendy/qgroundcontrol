#include "ForceFeedback.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

#include "Fact.h"
#include "JoystickSettings.h"
#include "QGCLoggingCategory.h"
#include "Vehicle.h"

QGC_LOGGING_CATEGORY(ForceFeedbackLog, "Joystick.ForceFeedback")

using namespace std::chrono_literals;

namespace {

constexpr auto kForceInterval = 5ms;
constexpr auto kEffectDuration = 10s;
constexpr auto kEffectExtendInterval = 4s;
constexpr auto kPreviewDuration = 15s;

constexpr int kPushSteps = 80;
constexpr int kPushRampSteps = 20;
constexpr auto kPushPause = 500ms;
constexpr float kMinPushForce = 0.1F;
constexpr float kMaxPushForce = 0.2F;
constexpr float kMinPushTravel = 0.002F;
constexpr float kMaxPushTravel = 0.15F;

// What the effects are computed from: speed, yaw rate, vibration and, as a fallback, acceleration
constexpr std::array<uint16_t, 4> kTelemetryMessages = {MAVLINK_MSG_ID_VFR_HUD, MAVLINK_MSG_ID_ATTITUDE, MAVLINK_MSG_ID_VIBRATION, MAVLINK_MSG_ID_SCALED_IMU};

}  // namespace

ForceFeedback::ForceFeedback(JoystickSettings* settings, QObject* parent)
    : QObject(parent)
    , _settings(settings)
{
    for (Fact* const fact : {_settings->forceFeedbackStrength(), _settings->forceFeedbackCentering(), _settings->forceFeedbackDamping(), _settings->forceFeedbackCornering(),
                             _settings->forceFeedbackTerrain(), _settings->forceFeedbackFullSpeed(), _settings->forceFeedbackTerrainThreshold()}) {
        (void) connect(fact, &Fact::rawValueChanged, this, &ForceFeedback::_applySettings);
    }
    (void) connect(_settings->forceFeedbackEnabled(), &Fact::rawValueChanged, this, &ForceFeedback::_updateTask);
    (void) connect(_settings->forceFeedbackDirection(), &Fact::rawValueChanged, this, [this]() {
        emit directionKnownChanged();
        _updateTask();
    });
    // Another axis can be wired the other way round
    (void) connect(_settings->forceFeedbackSteeringAxis(), &Fact::rawValueChanged, this, [this]() { _settings->forceFeedbackDirection()->setRawValue(0); });
    (void) connect(_settings->forceFeedbackTelemetryRate(), &Fact::rawValueChanged, this, [this]() {
        if (driving()) {
            _requestMessageRates();
        }
    });
    _applySettings();
}

ForceFeedback::~ForceFeedback()
{
    _stopWorker();
}

void ForceFeedback::setOutput(std::unique_ptr<ForceOutput> output)
{
    if (!output && !_output) {
        return;
    }

    const bool wasAvailable = available();
    _detectionRequested = false;
    _previewRequested = false;
    _stopWorker();
    _output = std::move(output);
    _task = Task::None;
    _updateTask();
    emit taskChanged();
    if (available() != wasAvailable) {
        emit availableChanged();
    }
}

void ForceFeedback::setVehicle(Vehicle* vehicle)
{
    if (_vehicle == vehicle) {
        return;
    }

    (void) disconnect(_messageConnection);
    if (driving()) {
        _releaseMessageRates();
    }
    _vehicle = vehicle;
    {
        const std::scoped_lock lock(_sharedMutex);
        _sharedTelemetry = SteeringTelemetry();
    }
    if (vehicle) {
        _messageConnection = connect(vehicle, &Vehicle::mavlinkMessageReceived, this, [this](const mavlink_message_t& message) {
            if (_vehicle && (message.compid == _vehicle->compId())) {
                const std::scoped_lock lock(_sharedMutex);
                _sharedTelemetry.update(message, std::chrono::steady_clock::now());
            }
        });
    }
    if (vehicle && driving()) {
        _requestMessageRates();
    }
    _updateTask();
}

void ForceFeedback::setSuspended(bool suspended)
{
    if (_suspended != suspended) {
        _suspended = suspended;
        _detectionRequested = false;
        _previewRequested = false;
        _updateTask();
    }
}

void ForceFeedback::toggleEnabled()
{
    Fact* const enabled = _settings->forceFeedbackEnabled();
    enabled->setRawValue(!enabled->rawValue().toBool());
}

bool ForceFeedback::directionKnown() const
{
    return _settings->forceFeedbackDirection()->rawValue().toInt() != 0;
}

void ForceFeedback::detectDirection()
{
    _setErrorText(QString());
    _previewRequested = false;
    _detectionRequested = available() && !_suspended;
    _updateTask();
}

void ForceFeedback::startPreview()
{
    _setErrorText(QString());
    _previewRequested = available() && !_suspended && directionKnown();
    _updateTask();
}

void ForceFeedback::stopPreview()
{
    _previewRequested = false;
    _updateTask();
}

void ForceFeedback::_applySettings()
{
    const auto share = [](Fact* fact) { return fact->rawValue().toFloat() / 100.F; };
    const std::scoped_lock lock(_sharedMutex);
    _sharedSettings = {
        .strength = share(_settings->forceFeedbackStrength()),
        .centering = share(_settings->forceFeedbackCentering()),
        .damping = share(_settings->forceFeedbackDamping()),
        .cornering = share(_settings->forceFeedbackCornering()),
        .terrain = share(_settings->forceFeedbackTerrain()),
        .fullSpeed = _settings->forceFeedbackFullSpeed()->rawValue().toFloat(),
        .terrainThreshold = _settings->forceFeedbackTerrainThreshold()->rawValue().toFloat(),
    };
}

void ForceFeedback::_updateTask()
{
    Task task = Task::None;
    if (available() && !_suspended) {
        if (_detectionRequested) {
            task = Task::DetectDirection;
        } else if (_previewRequested) {
            task = Task::Preview;
        } else if (_vehicle && directionKnown() && _settings->forceFeedbackEnabled()->rawValue().toBool()) {
            task = Task::Drive;
        }
    }
    if (task == _task) {
        return;
    }

    _stopWorker();
    if (driving()) {
        _releaseMessageRates();
    }
    _task = task;
    if (driving()) {
        _requestMessageRates();
    }
    if (_task != Task::None) {
        _startWorker();
    }
    emit taskChanged();
}

void ForceFeedback::_startWorker()
{
    const Task task = _task;
    const int axis = _settings->forceFeedbackSteeringAxis()->rawValue().toInt();
    const float direction = _settings->forceFeedbackDirection()->rawValue().toFloat();
    const float pushForce = std::clamp(_settings->forceFeedbackStrength()->rawValue().toFloat() / 100.F, kMinPushForce, kMaxPushForce);

    _stopRequested = false;
    _worker.reset(QThread::create([this, task, axis, direction, pushForce]() {
        // Results are queued to the main thread, where a stopped worker's are ignored
        QThread* const worker = QThread::currentThread();
        const auto report = [this, worker](auto handler) {
            (void) QMetaObject::invokeMethod(
                this,
                [this, worker, handler]() {
                    if (_worker.get() == worker) {
                        handler();
                    }
                },
                Qt::QueuedConnection);
        };

        if (task == Task::DetectDirection) {
            const DetectionResult result = _detectDirection(pushForce, axis);
            report([this, result]() { _handleDetectionResult(result); });
        } else if (!_runEffects(task, axis, direction)) {
            report([this]() { _handleOutputFailed(); });
        } else if (task == Task::Preview) {
            report([this]() { stopPreview(); });
        }
    }));
    _worker->setObjectName(QStringLiteral("ForceFeedback"));
    _worker->start(QThread::TimeCriticalPriority);
}

void ForceFeedback::_stopWorker()
{
    if (_worker) {
        _stopRequested = true;
        (void) _worker->wait();
        _worker.reset();
    }
}

void ForceFeedback::_setErrorText(const QString& errorText)
{
    if (_errorText != errorText) {
        _errorText = errorText;
        emit errorTextChanged();
    }
}

void ForceFeedback::_handleDetectionResult(DetectionResult result)
{
    _detectionRequested = false;
    switch (result) {
    case DetectionResult::Positive:
    case DetectionResult::Negative:
        _settings->forceFeedbackDirection()->setRawValue((result == DetectionResult::Positive) ? 1 : -1);
        break;
    case DetectionResult::Unclear:
        _settings->forceFeedbackDirection()->setRawValue(0);
        _setErrorText(tr("The wheel did not follow the test pushes. Let go of it, check the steering axis and try again."));
        break;
    case DetectionResult::OutputFailed:
        _handleOutputFailed();
        return;
    }
    _updateTask();
}

void ForceFeedback::_handleOutputFailed()
{
    qCWarning(ForceFeedbackLog) << "Steering wheel stopped accepting force feedback";
    _setErrorText(tr("The wheel stopped accepting force feedback. Reconnect it to try again."));
    setOutput(nullptr);
}

void ForceFeedback::_requestMessageRates()
{
    // Autopilots refuse rates close to their main loop's, which is only 50 Hz on ArduPilot rovers
    Fact* const rateFact = _settings->forceFeedbackTelemetryRate();
    const int rate = std::min(rateFact->rawValue().toInt(), rateFact->rawMax().toInt());
    if (rate <= 0) {
        _releaseMessageRates();
        return;
    }
    if (_vehicle) {
        for (const uint16_t messageId : kTelemetryMessages) {
            _vehicle->setMessageRate(static_cast<uint8_t>(_vehicle->compId()), messageId, rate);
        }
        _messageRatesRequested = true;
    }
}

void ForceFeedback::_releaseMessageRates()
{
    if (_messageRatesRequested && _vehicle) {
        for (const uint16_t messageId : kTelemetryMessages) {
            _vehicle->setMessageRate(static_cast<uint8_t>(_vehicle->compId()), messageId, 0 /* the vehicle's default */);
        }
    }
    _messageRatesRequested = false;
}

ForceFeedback::DetectionResult ForceFeedback::_detectDirection(float force, int axis)
{
    // One push is not enough: a hand turning the wheel could reverse the result, and centering would then push outwards
    float positiveTravel = 0.F;
    float negativeTravel = 0.F;
    QThread::sleep(kPushPause);
    if (!_pushWheel(force, axis, positiveTravel)) {
        return DetectionResult::OutputFailed;
    }
    QThread::sleep(kPushPause);
    if (!_pushWheel(-force, axis, negativeTravel)) {
        return DetectionResult::OutputFailed;
    }
    qCDebug(ForceFeedbackLog) << "Travel with positive force:" << positiveTravel << "negative force:" << negativeTravel;
    if ((std::abs(positiveTravel) < kMinPushTravel) || (std::abs(negativeTravel) < kMinPushTravel) || ((positiveTravel > 0.F) == (negativeTravel > 0.F))) {
        return DetectionResult::Unclear;
    }
    return (positiveTravel > 0.F) ? DetectionResult::Positive : DetectionResult::Negative;
}

bool ForceFeedback::_pushWheel(float force, int axis, float& travel)
{
    const float before = _output->axisPosition(axis);
    bool ok = _output->start(kEffectDuration);
    for (int step = 0; ok && (step < kPushSteps) && !_stopRequested && (std::abs(travel) < kMaxPushTravel); step++) {
        ok = _output->setForce(force * std::min(static_cast<float>(step) / kPushRampSteps, 1.F));
        QThread::sleep(kForceInterval);
        travel = _output->axisPosition(axis) - before;
    }
    _output->stop();
    return ok;
}

bool ForceFeedback::_runEffects(Task task, int axis, float direction)
{
    using Clock = std::chrono::steady_clock;

    SteeringForceModel model;
    bool ok = _output->start(kEffectDuration);
    const Clock::time_point started = Clock::now();
    Clock::time_point previous = started;
    Clock::time_point extended = started;
    while (ok && !_stopRequested) {
        QThread::sleep(kForceInterval);
        const Clock::time_point now = Clock::now();
        SteeringForceModel::Settings settings;
        SteeringTelemetry::State telemetry;
        {
            const std::scoped_lock lock(_sharedMutex);
            settings = _sharedSettings;
            telemetry = _sharedTelemetry.state(now);
        }
        if (task == Task::Preview) {
            // Smooth first, then rough
            const bool rough = (now - started) > (kPreviewDuration / 2);
            telemetry = {.connected = true, .speed = settings.fullSpeed, .lateralAcceleration = 0.F, .yawRate = 0.F, .vibration = rough ? (settings.terrainThreshold + 3.F) : 0.F};
            if ((now - started) > kPreviewDuration) {
                break;
            }
        }

        const float seconds = std::chrono::duration<float>(now - previous).count();
        previous = now;
        ok = _output->setForce(model.update(settings, telemetry, _output->axisPosition(axis), seconds) * direction);
        if (ok && ((now - extended) > kEffectExtendInterval)) {
            extended = now;
            ok = _output->extend();
        }
    }
    _output->stop();
    return ok;
}
