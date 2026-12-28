#pragma once

#include <atomic>
#include <memory>
#include <mutex>

#include <QtCore/QObject>
#include <QtCore/QPointer>
#include <QtCore/QString>
#include <QtCore/QThread>
#include <QtQmlIntegration/QtQmlIntegration>

#include "ForceOutput.h"
#include "SteeringForceModel.h"
#include "SteeringTelemetry.h"

class JoystickSettings;
class Vehicle;

/// Drives the force feedback of a steering wheel from the telemetry of the vehicle it controls.
/// Used from the main thread; the force itself is computed and sent on a thread of its own.
class ForceFeedback : public QObject
{
    Q_OBJECT
    QML_ELEMENT
    QML_UNCREATABLE("")

    // clang-format off
    Q_PROPERTY(bool    available      READ available      NOTIFY availableChanged)
    Q_PROPERTY(bool    directionKnown READ directionKnown NOTIFY directionKnownChanged)
    Q_PROPERTY(bool    detecting      READ detecting      NOTIFY taskChanged)
    Q_PROPERTY(bool    previewing     READ previewing     NOTIFY taskChanged)
    Q_PROPERTY(bool    driving        READ driving        NOTIFY taskChanged)
    Q_PROPERTY(QString errorText      READ errorText      NOTIFY errorTextChanged)
    // clang-format on

public:
    explicit ForceFeedback(JoystickSettings* settings, QObject* parent = nullptr);
    ~ForceFeedback() override;

    /// The wheel's force feedback, or nullptr when it has none or is no longer in use
    void setOutput(std::unique_ptr<ForceOutput> output);

    /// The vehicle this wheel is controlling, or nullptr
    void setVehicle(Vehicle* vehicle);

    /// Holds back all force, for example while the axes are being calibrated
    void setSuspended(bool suspended);

    /// Turns force feedback on or off
    void toggleEnabled();

    bool available() const { return _output != nullptr; }

    /// Which way a positive force turns the wheel has to be measured once; no force is sent before that
    bool directionKnown() const;

    bool detecting() const { return _task == Task::DetectDirection; }

    bool previewing() const { return _task == Task::Preview; }

    bool driving() const { return _task == Task::Drive; }

    QString errorText() const { return _errorText; }

    /// Pushes the wheel gently both ways to measure which way it turns
    Q_INVOKABLE void detectDirection();

    /// Plays the effects for a moment as if the vehicle was driving over rough terrain
    Q_INVOKABLE void startPreview();

    Q_INVOKABLE void stopPreview();

signals:
    void availableChanged();
    void directionKnownChanged();
    void taskChanged();
    void errorTextChanged();

private:
    enum class Task
    {
        None,
        DetectDirection,
        Preview,
        Drive,
    };

    enum class DetectionResult
    {
        Positive,
        Negative,
        Unclear,
        OutputFailed,
    };

    void _applySettings();
    void _updateTask();
    void _startWorker();
    void _stopWorker();
    void _setErrorText(const QString& errorText);
    void _handleDetectionResult(DetectionResult result);
    void _handleOutputFailed();
    void _requestMessageRates();
    void _releaseMessageRates();

    // Run on the worker thread
    DetectionResult _detectDirection(float force, int axis);
    bool _pushWheel(float force, int axis, float& travel);
    bool _runEffects(Task task, int axis, float direction);

    JoystickSettings* const _settings;
    std::unique_ptr<ForceOutput> _output;
    QPointer<Vehicle> _vehicle;
    QMetaObject::Connection _messageConnection;
    bool _messageRatesRequested = false;
    bool _suspended = false;
    bool _detectionRequested = false;
    bool _previewRequested = false;
    QString _errorText;

    Task _task = Task::None;
    std::unique_ptr<QThread> _worker;
    std::atomic_bool _stopRequested = false;

    std::mutex _sharedMutex;  ///< Guards what the worker reads while it runs
    SteeringForceModel::Settings _sharedSettings;
    SteeringTelemetry _sharedTelemetry;
};
