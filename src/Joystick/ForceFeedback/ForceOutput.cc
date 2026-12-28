#include "ForceOutput.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include <SDL3/SDL.h>

#include <QtCore/QtGlobal>

#include "PidDescriptor.h"
#include "QGCLoggingCategory.h"

QGC_LOGGING_CATEGORY(ForceOutputLog, "Joystick.ForceOutput")

namespace {

using ReportType = PidDescriptor::ReportType;

// Usage IDs from the USB "Device Class Definition for Physical Interface Devices"
constexpr uint16_t SET_EFFECT_REPORT = 0x21;
constexpr uint16_t EFFECT_BLOCK_INDEX = 0x22;
constexpr uint16_t EFFECT_TYPE = 0x25;
constexpr uint16_t ET_CONSTANT_FORCE = 0x26;
constexpr uint16_t DURATION = 0x50;
constexpr uint16_t GAIN = 0x52;
constexpr uint16_t TRIGGER_BUTTON = 0x53;
constexpr uint16_t DIRECTION_ENABLE = 0x56;
constexpr uint16_t DIRECTION = 0x57;
constexpr uint16_t MAGNITUDE = 0x70;
constexpr uint16_t SET_CONSTANT_FORCE_REPORT = 0x73;
constexpr uint16_t EFFECT_OPERATION_REPORT = 0x77;
constexpr uint16_t EFFECT_OPERATION = 0x78;
constexpr uint16_t OP_EFFECT_START = 0x79;
constexpr uint16_t OP_EFFECT_STOP = 0x7B;
constexpr uint16_t LOOP_COUNT = 0x7C;
constexpr uint16_t DEVICE_GAIN_REPORT = 0x7D;
constexpr uint16_t DEVICE_GAIN = 0x7E;
constexpr uint16_t BLOCK_LOAD_REPORT = 0x89;
constexpr uint16_t BLOCK_LOAD_STATUS = 0x8B;
constexpr uint16_t BLOCK_LOAD_SUCCESS = 0x8C;
constexpr uint16_t BLOCK_FREE_REPORT = 0x90;
constexpr uint16_t DEVICE_CONTROL_REPORT = 0x96;
constexpr uint16_t DC_ENABLE_ACTUATORS = 0x97;
constexpr uint16_t DC_STOP_ALL_EFFECTS = 0x99;
constexpr uint16_t DC_DEVICE_RESET = 0x9A;
constexpr uint16_t CREATE_NEW_EFFECT_REPORT = 0xAB;

class SdlJoystickForceOutput : public ForceOutput
{
public:
    explicit SdlJoystickForceOutput(SDL_Joystick* joystick)
        : _joystick(joystick)
    {}

    ~SdlJoystickForceOutput() override { SDL_CloseJoystick(_joystick); }

    float axisPosition(int axis) override
    {
        SDL_UpdateJoysticks();
        return static_cast<float>(SDL_GetJoystickAxis(_joystick, axis)) / 32768.F;
    }

private:
    SDL_Joystick* _joystick = nullptr;
};

/// Force feedback through the operating system's driver
class SdlForceOutput : public SdlJoystickForceOutput
{
public:
    SdlForceOutput(SDL_Joystick* joystick, SDL_Haptic* haptic)
        : SdlJoystickForceOutput(joystick)
        , _haptic(haptic)
    {
        SDL_zero(_effect);
        _effect.constant.type = SDL_HAPTIC_CONSTANT;
        _effect.constant.direction.type = SDL_HAPTIC_STEERING_AXIS;
    }

    ~SdlForceOutput() override
    {
        stop();
        SDL_CloseHaptic(_haptic);
        SDL_QuitSubSystem(SDL_INIT_HAPTIC);
    }

    bool start(std::chrono::milliseconds maxDuration) override
    {
        stop();
        _effect.constant.length = static_cast<Uint32>(maxDuration.count());
        _effect.constant.level = 0;
        _effectId = SDL_CreateHapticEffect(_haptic, &_effect);
        return extend();
    }

    bool extend() override { return (_effectId >= 0) && SDL_RunHapticEffect(_haptic, _effectId, 1); }

    bool setForce(float force) override
    {
        _effect.constant.level = static_cast<Sint16>(std::lround(std::clamp(force, -1.F, 1.F) * SDL_MAX_SINT16));
        return (_effectId >= 0) && SDL_UpdateHapticEffect(_haptic, _effectId, &_effect);
    }

    void stop() override
    {
        if (_effectId >= 0) {
            SDL_StopHapticEffect(_haptic, _effectId);
            SDL_DestroyHapticEffect(_haptic, _effectId);
            _effectId = -1;
        }
    }

private:
    SDL_Haptic* _haptic = nullptr;
    SDL_HapticEffect _effect;
    SDL_HapticEffectID _effectId = -1;
};

/// Force feedback without a driver, for wheels that follow the USB standard
class PidForceOutput : public SdlJoystickForceOutput
{
public:
    PidForceOutput(SDL_Joystick* joystick, SDL_hid_device* device, PidDescriptor descriptor)
        : SdlJoystickForceOutput(joystick)
        , _device(device)
        , _descriptor(std::move(descriptor))
    {}

    ~PidForceOutput() override
    {
        stop();
        SDL_hid_close(_device);
    }

    [[nodiscard]] static bool isSupported(const PidDescriptor& descriptor)
    {
        return descriptor.find(ReportType::Output, SET_CONSTANT_FORCE_REPORT, MAGNITUDE) && descriptor.find(ReportType::Output, EFFECT_OPERATION, OP_EFFECT_START) &&
            descriptor.find(ReportType::Output, SET_EFFECT_REPORT, DURATION) && descriptor.find(ReportType::Feature, CREATE_NEW_EFFECT_REPORT, ET_CONSTANT_FORCE) &&
            descriptor.find(ReportType::Feature, BLOCK_LOAD_REPORT, EFFECT_BLOCK_INDEX);
    }

    bool start(std::chrono::milliseconds maxDuration) override
    {
        stop();
        if (!_deviceControl(DC_DEVICE_RESET)) {
            return false;
        }
        SDL_Delay(50);  // Actuators ignore commands while the device resets
        if (!_deviceControl(DC_ENABLE_ACTUATORS)) {
            return false;
        }
        (void) _sendReport(DEVICE_GAIN_REPORT, DEVICE_GAIN, [](auto& report, const auto& field) { PidDescriptor::setValue(report, field, DEVICE_GAIN, field.logicalMax); });
        return _createEffect() && setForce(0.F) && _setEffect(maxDuration) && setForce(0.F) && extend();
    }

    bool extend() override { return _blockIndex && _operateEffect(OP_EFFECT_START); }

    bool setForce(float force) override
    {
        return _blockIndex && _sendReport(SET_CONSTANT_FORCE_REPORT, MAGNITUDE, [force](auto& report, const auto& field) {
                   PidDescriptor::setValue(report, field, MAGNITUDE, static_cast<int32_t>(std::lround(std::clamp(force, -1.F, 1.F) * static_cast<float>(field.logicalMax))));
               });
    }

    void stop() override
    {
        if (!_blockIndex) {
            return;
        }
        (void) setForce(0.F);
        (void) _operateEffect(OP_EFFECT_STOP);
        (void) _sendReport(BLOCK_FREE_REPORT, EFFECT_BLOCK_INDEX, [](auto&, const auto&) {});
        (void) _deviceControl(DC_STOP_ALL_EFFECTS);
        _blockIndex.reset();
    }

private:
    /// Fills and sends the output report that holds the given field, addressed to our effect when it has a block index.
    template <typename Fill>
    [[nodiscard]] bool _sendReport(uint16_t collection, uint16_t usage, Fill fill)
    {
        const PidDescriptor::Field* const field = _descriptor.find(ReportType::Output, collection, usage);
        if (!field) {
            return false;
        }
        PidDescriptor::Report report = _descriptor.makeReport(*field);
        fill(report, *field);
        const PidDescriptor::Field* const blockIndex = _descriptor.find(ReportType::Output, collection, EFFECT_BLOCK_INDEX);
        if (blockIndex && _blockIndex) {
            PidDescriptor::setValue(report, *blockIndex, EFFECT_BLOCK_INDEX, static_cast<int32_t>(*_blockIndex));
        }
        return SDL_hid_write(_device, report.data(), report.size()) >= 0;
    }

    [[nodiscard]] bool _deviceControl(uint16_t command)
    {
        return _sendReport(DEVICE_CONTROL_REPORT, command, [command](auto& report, const auto& field) { PidDescriptor::select(report, field, command); });
    }

    [[nodiscard]] bool _operateEffect(uint16_t operation)
    {
        return _sendReport(EFFECT_OPERATION_REPORT, operation, [this, operation](auto& report, const auto& field) {
            PidDescriptor::select(report, field, operation);
            _set(report, EFFECT_OPERATION_REPORT, LOOP_COUNT, 1);
        });
    }

    [[nodiscard]] bool _createEffect()
    {
        const PidDescriptor::Field* const type = _descriptor.find(ReportType::Feature, CREATE_NEW_EFFECT_REPORT, ET_CONSTANT_FORCE);
        const PidDescriptor::Field* const blockIndex = _descriptor.find(ReportType::Feature, BLOCK_LOAD_REPORT, EFFECT_BLOCK_INDEX);
        const PidDescriptor::Field* const status = _descriptor.find(ReportType::Feature, BLOCK_LOAD_STATUS, BLOCK_LOAD_SUCCESS);
        if (!type || !blockIndex) {
            return false;
        }

        PidDescriptor::Report report = _descriptor.makeReport(*type);
        PidDescriptor::select(report, *type, ET_CONSTANT_FORCE);
        if (SDL_hid_send_feature_report(_device, report.data(), report.size()) < 0) {
            return false;
        }

        // Wheels may still report the previous state right after the request
        for (int attempt = 0; attempt < 20; attempt++) {
            SDL_Delay(5);
            PidDescriptor::Report load = _descriptor.makeReport(*blockIndex);
            const int size = SDL_hid_get_feature_report(_device, load.data(), load.size());
            if (size <= 0) {
                continue;
            }
            load.resize(static_cast<size_t>(size));
            const std::optional<uint32_t> index = PidDescriptor::value(load, *blockIndex, EFFECT_BLOCK_INDEX);
            const bool loaded = !status || (PidDescriptor::value(load, *status, BLOCK_LOAD_SUCCESS) == 1U);
            if (loaded && index && (*index > 0)) {
                _blockIndex = index;
                return true;
            }
        }
        SDL_SetError("The wheel did not allocate an effect");
        return false;
    }

    [[nodiscard]] bool _setEffect(std::chrono::milliseconds maxDuration)
    {
        return _sendReport(SET_EFFECT_REPORT, DURATION, [this, maxDuration](auto& report, const auto& duration) {
            PidDescriptor::setValue(report, duration, DURATION, static_cast<int32_t>(maxDuration.count()));
            if (const auto* const type = _descriptor.find(ReportType::Output, EFFECT_TYPE, ET_CONSTANT_FORCE)) {
                PidDescriptor::select(report, *type, ET_CONSTANT_FORCE);
            }
            if (const auto* const gain = _descriptor.find(ReportType::Output, SET_EFFECT_REPORT, GAIN)) {
                PidDescriptor::setValue(report, *gain, GAIN, gain->logicalMax);
            }
            if (const auto* const trigger = _descriptor.find(ReportType::Output, SET_EFFECT_REPORT, TRIGGER_BUTTON)) {
                PidDescriptor::setNull(report, *trigger, TRIGGER_BUTTON);
            }
            _set(report, SET_EFFECT_REPORT, DIRECTION_ENABLE, 1);
            _setDirection(report);
        });
    }

    void _set(PidDescriptor::Report& report, uint16_t collection, uint16_t usage, int32_t value) const
    {
        if (const auto* const field = _descriptor.find(ReportType::Output, collection, usage)) {
            PidDescriptor::setValue(report, *field, usage, value);
        }
    }

    /// Points the force along the steering axis: a quarter turn, in whatever unit the wheel uses for a full one.
    void _setDirection(PidDescriptor::Report& report) const
    {
        if (const auto* const field = _descriptor.findFirst(ReportType::Output, DIRECTION)) {
            PidDescriptor::setFirst(report, *field, static_cast<int32_t>(std::lround(field->logicalMax / 4.0)));
        }
    }

    SDL_hid_device* _device = nullptr;
    PidDescriptor _descriptor;
    std::optional<uint32_t> _blockIndex;
};

std::unique_ptr<ForceOutput> openPid([[maybe_unused]] SDL_Joystick* joystick)
{
#if !defined(Q_OS_ANDROID) && !defined(Q_OS_IOS)
    const Uint16 vendorId = SDL_GetJoystickVendor(joystick);
    const Uint16 productId = SDL_GetJoystickProduct(joystick);
    if ((vendorId == 0) || (productId == 0)) {
        return nullptr;  // SDL_hid_enumerate would match every device
    }

    std::unique_ptr<ForceOutput> output;
    SDL_hid_device_info* const devices = SDL_hid_enumerate(vendorId, productId);
    for (const SDL_hid_device_info* info = devices; info && !output; info = info->next) {
        SDL_hid_device* const device = SDL_hid_open_path(info->path);
        if (!device) {
            continue;
        }
        std::vector<uint8_t> raw(4096);
        const int size = SDL_hid_get_report_descriptor(device, raw.data(), raw.size());
        raw.resize(static_cast<size_t>(std::max(size, 0)));
        PidDescriptor descriptor(raw);
        if (PidForceOutput::isSupported(descriptor)) {
            output = std::make_unique<PidForceOutput>(joystick, device, std::move(descriptor));
        } else {
            SDL_hid_close(device);
        }
    }
    SDL_hid_free_enumeration(devices);
    return output;
#else
    return nullptr;
#endif
}

}  // namespace

std::unique_ptr<ForceOutput> ForceOutput::open(int joystickInstanceId)
{
    SDL_Joystick* const joystick = SDL_OpenJoystick(static_cast<SDL_JoystickID>(joystickInstanceId));
    if (!joystick) {
        return nullptr;
    }

    if (SDL_InitSubSystem(SDL_INIT_HAPTIC)) {
        if (SDL_Haptic* const haptic = SDL_OpenHapticFromJoystick(joystick)) {
            if (SDL_GetHapticFeatures(haptic) & SDL_HAPTIC_CONSTANT) {
                qCDebug(ForceOutputLog) << "Using the operating system driver for" << SDL_GetJoystickName(joystick);
                return std::make_unique<SdlForceOutput>(joystick, haptic);
            }
            SDL_CloseHaptic(haptic);
        }
        SDL_QuitSubSystem(SDL_INIT_HAPTIC);
    }

    if (std::unique_ptr<ForceOutput> output = openPid(joystick)) {
        qCDebug(ForceOutputLog) << "Using standard USB force feedback for" << SDL_GetJoystickName(joystick);
        return output;
    }
    qCDebug(ForceOutputLog) << "No force feedback on" << SDL_GetJoystickName(joystick);
    SDL_CloseJoystick(joystick);
    return nullptr;
}
