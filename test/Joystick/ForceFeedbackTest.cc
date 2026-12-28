#include "ForceFeedbackTest.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>

#include <QtTest/QTest>

#include "Fact.h"
#include "FakeForceOutput.h"
#include "ForceFeedback.h"
#include "JoystickSettings.h"
#include "PidDescriptor.h"
#include "SteeringForceModel.h"
#include "SteeringTelemetry.h"

using namespace std::chrono_literals;

UT_REGISTER_TEST(ForceFeedbackTest)

namespace {

// HID report descriptor of a Moza R3 with pedals
constexpr const char* kWheelDescriptor =
    "05010904a1018501a10005010930150027ffff0000751095018102093109320933093409350937093616008026ff7f75109507810205010939150025"
    "073500463b016514750495018142050919012980150025019580750181029501750481030600ff090116008026ff7f752095028102c00600ff0910a1"
    "0185160920170000000027ffffffff752095049102c00600ff0910a10185170920170000000027ffffffff752095029102c00600ff0900a101851809"
    "0115002501750195089102c00600ff0900a10185af0901150026040075089501b1020902090375209502b102090475409501b10285af090115002604"
    "0075089501910209020903752095029102090475409501910285af090115002604007508950181020902090375209502810209047540950181028514"
    "0905150026ffff36008046ff7f75109519910285150905150026ffff36008046ff7f7510950a9102c0050f0992a102850209221501250a3501450a75"
    "0895018102099f09a009a409a60994150025013500450175019505810295038103c00921a102850109221501250a3501450a7508950191020925a102"
    "09260927093009310932093309340940094109420943250b15013501450b750895019100c009500954095109a7150026ff7f350046ff7f66031055fd"
    "75109504910255006600000952150026ff003500461027750895019102095315012508350145087508950191020955a1020501093009311500250175"
    "0195029102c0050f095695019102950591030957a1020b01000a000b02000a00661400150027a08c0000350047a08c00006600007510950291025500"
    "660000c0050f0958a1020b01000a000b02000a0026fd7f751095029102c0c0095aa102850209221501250a3501450a750895019102095b095d160000"
    "26ff7f36000046ff7f751095029102095c095e66031055fd27ff7f000047ff7f0000752091026600005500c0095fa102850309221501250a3501450a"
    "750895019102092315002503350045037504950191020958a1020b01000a000b02000a00750295029102c016008026ff7f36008046ff7f0960751095"
    "01910236008046ff7f096109629502910216000026ff7f36000046ff7f09630964751095029102096546ff7f95019102c0096ea10285040922150125"
    "0a3501450a750895019102097016000026ff7f36000026ff7f751095019102096f16008026ff7f36008046ff7f950175109102097166140055fe1500"
    "279f8c00003500479f8c00007510950191020972150127ff7f0000350147ff7f000066031055fd7520950191026600005500c00973a1028505092215"
    "01250a3501450a750895019102097016008026ff7f36008046ff7f751095019102c00974a102850609221501250a3501450a75089501910209750976"
    "16008026ff7f36008046ff7f751095029102c0050f0977a102850a09221501250a3501450a7508950191020978a1020979097a097b15012503750895"
    "019100c0097c150026ff00350046ff009102c00990a102850b0922250a15013501450a750895019102c00995a102850c0996a102099709980999099a"
    "099b099c15012506750195089102c0c0097da102850d097e150026ff003500461027750895019102c009aba10285110925a102092609270930093109"
    "32093309340940094109420943250b15013501450b75089501b100c00501093b150026ff01350046ff01750a9501b1027506b101c0050f0989a10285"
    "120922250a15013501450a75089501b102098ba102098c098d098e250315013501450375089501b100c009ac150027ffff0000350047ffff00007510"
    "9501b100c0097fa10285130980751095011500350027ffff000047ffff0000b102098326ff0046ff0075089501b10209a909aa750195021500250135"
    "004501b10275069501b103c0c0";

constexpr float kStep = 0.005F;
constexpr float kStandardGravity = 9.80665F;

const SteeringTelemetry::TimePoint kStart{1h};

SteeringForceModel::Settings centeringOnly()
{
    return {.strength = 0.5F, .centering = 0.3F, .damping = 0.F, .cornering = 0.F, .terrain = 0.F, .fullSpeed = 10.F, .terrainThreshold = 5.F};
}

struct ForceRange
{
    float min = 0.F;
    float max = 0.F;
};

/// Forces over the last second of @a seconds with the wheel held at @a position
ForceRange steadyForce(const SteeringForceModel::Settings& settings, const SteeringTelemetry::State& telemetry, float position, float seconds = 3.F)
{
    SteeringForceModel model;
    ForceRange range{1.F, -1.F};
    for (float time = 0.F; time < seconds; time += kStep) {
        const float force = model.update(settings, telemetry, position, kStep);
        if (time > (seconds - 1.F)) {
            range = {std::min(range.min, force), std::max(range.max, force)};
        }
    }
    return range;
}

using Feed = std::function<void(SteeringTelemetry&, SteeringTelemetry::TimePoint)>;

mavlink_message_t speedMessage(float speed)
{
    mavlink_message_t message{};
    (void) mavlink_msg_vfr_hud_pack(1, 1, &message, speed, speed, 0, 0, 0.F, 0.F);
    return message;
}

mavlink_message_t yawRateMessage(float yawRate)
{
    mavlink_message_t message{};
    (void) mavlink_msg_attitude_pack(1, 1, &message, 0, 0.F, 0.F, 0.F, 0.F, 0.F, yawRate);
    return message;
}

mavlink_message_t vibrationMessage(float vibration)
{
    mavlink_message_t message{};
    (void) mavlink_msg_vibration_pack(1, 1, &message, 0, 99.F, 99.F, vibration, 0, 0, 0);
    return message;
}

mavlink_message_t scaledImuMessage(int16_t lateral, int16_t vertical)
{
    mavlink_message_t message{};
    (void) mavlink_msg_scaled_imu_pack(1, 1, &message, 0, 0, lateral, vertical, 0, 0, 0, 0, 0, 0, 0);
    return message;
}

/// Settings of a wheel whose direction has not been detected yet
std::unique_ptr<JoystickSettings> makeSettings()
{
    auto settings = std::make_unique<JoystickSettings>(QStringLiteral("ForceFeedbackTest Wheel"), 1, 0);
    settings->forceFeedbackEnabled()->setRawValue(false);
    settings->forceFeedbackDirection()->setRawValue(0);
    return settings;
}

}  // namespace

void ForceFeedbackTest::_descriptorTest()
{
    const QByteArray raw = QByteArray::fromHex(kWheelDescriptor);
    const PidDescriptor descriptor(std::span(reinterpret_cast<const uint8_t*>(raw.constData()), static_cast<size_t>(raw.size())));

    // Set Constant Force: report 5 with an effect block index and a signed 16 bit magnitude
    const PidDescriptor::Field* const magnitude = descriptor.find(PidDescriptor::ReportType::Output, 0x73, 0x70);
    QVERIFY(magnitude);
    QCOMPARE(magnitude->logicalMin, -32768);
    PidDescriptor::Report report = descriptor.makeReport(*magnitude);
    PidDescriptor::setValue(report, *magnitude, 0x70, -100000);
    QCOMPARE(report, (PidDescriptor::Report{0x05, 0x00, 0x00, 0x80}));

    // Device Control: one bit for each command
    const PidDescriptor::Field* const control = descriptor.findFirst(PidDescriptor::ReportType::Output, 0x96);
    QVERIFY(control);
    report = descriptor.makeReport(*control);
    PidDescriptor::select(report, *control, 0x9A);
    QCOMPARE(report, (PidDescriptor::Report{0x0C, 0x08}));

    QVERIFY(!PidDescriptor({}).find(PidDescriptor::ReportType::Output, 0x73, 0x70));
}

void ForceFeedbackTest::_telemetryTest_data()
{
    QTest::addColumn<Feed>("feed");
    QTest::addColumn<float>("lateralAcceleration");
    QTest::addColumn<float>("yawRate");
    QTest::addColumn<float>("vibration");

    QTest::newRow("yaw rate and vibration") << Feed([](SteeringTelemetry& telemetry, SteeringTelemetry::TimePoint now) {
        telemetry.update(speedMessage(5.F), now);
        telemetry.update(yawRateMessage(-0.8F), now);
        telemetry.update(vibrationMessage(12.F), now);
    }) << 4.F << 0.8F << 12.F;
    QTest::newRow("accelerometer without speed") << Feed([](SteeringTelemetry& telemetry, SteeringTelemetry::TimePoint now) {
        telemetry.update(yawRateMessage(1.F), now);
        telemetry.update(scaledImuMessage(-500, -1000), now);
    }) << (kStandardGravity / 2.F) << 1.F << 0.F;
    QTest::newRow("standing still") << Feed([](SteeringTelemetry& telemetry, SteeringTelemetry::TimePoint now) { telemetry.update(speedMessage(0.F), now); }) << 0.F << 0.F << 0.F;
}

void ForceFeedbackTest::_telemetryTest()
{
    QFETCH(const Feed, feed);
    QFETCH(const float, lateralAcceleration);
    QFETCH(const float, yawRate);
    QFETCH(const float, vibration);

    SteeringTelemetry telemetry;
    QVERIFY(!telemetry.state(kStart).connected);
    feed(telemetry, kStart);

    const SteeringTelemetry::State state = telemetry.state(kStart + 100ms);
    QVERIFY(state.connected);
    QVERIFY(std::abs(state.lateralAcceleration - lateralAcceleration) < 0.01F);
    QVERIFY(std::abs(state.yawRate - yawRate) < 0.01F);
    QVERIFY(std::abs(state.vibration - vibration) < 0.01F);
}

void ForceFeedbackTest::_staleTelemetryTest()
{
    // Without VIBRATION, roughness comes from how much the vertical acceleration varies
    SteeringTelemetry telemetry;
    SteeringTelemetry::TimePoint now = kStart;
    for (int i = 0; i < 50; i++, now += 20ms) {
        telemetry.update(scaledImuMessage(0, (i % 2) ? -500 : -1500), now);
    }
    telemetry.update(speedMessage(5.F), now);
    QVERIFY(telemetry.state(now).vibration > 3.F);

    // The heartbeat still arrives but the measurements stopped
    now += 2s;
    mavlink_message_t heartbeat{};
    (void) mavlink_msg_heartbeat_pack(1, 1, &heartbeat, MAV_TYPE_GROUND_ROVER, MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, 0);
    telemetry.update(heartbeat, now);
    QVERIFY(telemetry.state(now).connected);
    QCOMPARE(telemetry.state(now).speed, 0.F);
    QCOMPARE(telemetry.state(now).vibration, 0.F);

    QVERIFY(!telemetry.state(now + 2s).connected);
}

void ForceFeedbackTest::_centeringTest()
{
    const SteeringTelemetry::State standing{.connected = true};
    const SteeringTelemetry::State driving{.connected = true, .speed = 10.F};
    const SteeringTelemetry::State cornering{.connected = true, .speed = 0.F, .lateralAcceleration = 6.F};
    const SteeringTelemetry::State turningOnTheSpot{.connected = true, .yawRate = 1.F};
    SteeringForceModel::Settings settings = centeringOnly();

    // Towards the center from both sides, stronger at speed and never above the maximum
    QVERIFY(steadyForce(settings, driving, 0.5F).max < 0.F);
    QVERIFY(steadyForce(settings, driving, -0.5F).min > 0.F);
    QCOMPARE(steadyForce(settings, driving, 0.F).max, 0.F);
    QVERIFY(steadyForce(settings, driving, -0.5F).min > (2.F * steadyForce(settings, standing, -0.5F).max));
    QVERIFY(steadyForce(settings, driving, -1.F).max <= settings.strength);

    // The whole range of the setting is useful without speed
    SteeringForceModel::Settings strongest = settings;
    strongest.centering = 1.F;
    QCOMPARE(steadyForce(strongest, standing, -0.5F).max, settings.strength);
    QCOMPARE(steadyForce(strongest, driving, -0.5F).max, settings.strength);

    // Corners make the wheel heavier without pushing a centered wheel to either side
    settings.cornering = 0.5F;
    for (const SteeringTelemetry::State& turning : {cornering, turningOnTheSpot}) {
        QVERIFY(steadyForce(settings, turning, -0.1F).min > (3.F * steadyForce(settings, standing, -0.1F).max));
        QCOMPARE(steadyForce(settings, turning, 0.F).max, 0.F);
    }
    // How fast a 1:8 scale car usually turns while driving
    QVERIFY(steadyForce(settings, {.connected = true, .yawRate = 0.4F}, -0.1F).min > (3.F * steadyForce(settings, standing, -0.1F).max));

    // Damping works against the movement
    settings = centeringOnly();
    settings.centering = 0.F;
    settings.damping = 1.F;
    SteeringForceModel model;
    float force = 0.F;
    for (int i = 0; i < 200; i++) {
        force = model.update(settings, standing, -0.5F + (static_cast<float>(i) * kStep), kStep);
    }
    QVERIFY(force < 0.F);
}

void ForceFeedbackTest::_terrainTest()
{
    SteeringForceModel::Settings settings = centeringOnly();
    settings.terrain = 1.F;

    const ForceRange smooth = steadyForce(settings, {.connected = true, .vibration = settings.terrainThreshold}, 0.F);
    QCOMPARE(smooth.max, 0.F);

    // What a 1:8 scale car measures on rough ground
    const ForceRange rough = steadyForce(settings, {.connected = true, .vibration = settings.terrainThreshold + 3.F}, 0.F);
    QVERIFY(rough.min < -0.1F);
    QVERIFY(rough.max > 0.1F);
    const ForceRange rougher = steadyForce(settings, {.connected = true, .vibration = 60.F}, 0.F);
    QVERIFY(rougher.max > rough.max);
    QVERIFY(rougher.max <= settings.strength);

    // Still felt while centering already uses all of the force
    const ForceRange turned = steadyForce(settings, {.connected = true, .speed = settings.fullSpeed, .vibration = settings.terrainThreshold + 3.F}, -0.5F);
    QVERIFY((turned.max - turned.min) > (0.9F * (rough.max - rough.min)));
}

void ForceFeedbackTest::_lostVehicleTest()
{
    const SteeringForceModel::Settings settings = centeringOnly();
    SteeringForceModel model;
    float driving = 0.F;
    for (int i = 0; i < 400; i++) {
        driving = model.update(settings, {.connected = true, .speed = 10.F}, -0.5F, kStep);
    }
    QVERIFY(driving > 0.4F);

    // Fades instead of letting go at once
    const float justLost = model.update(settings, {}, -0.5F, kStep);
    QVERIFY(justLost > (driving * 0.9F));
    float lost = justLost;
    for (int i = 0; i < 200; i++) {
        lost = model.update(settings, {}, -0.5F, kStep);
    }
    QCOMPARE(lost, 0.F);
}

void ForceFeedbackTest::_detectDirectionTest_data()
{
    QTest::addColumn<float>("travelPerForce");
    QTest::addColumn<int>("direction");

    QTest::newRow("same way") << 0.05F << 1;
    QTest::newRow("reversed") << -0.05F << -1;
    QTest::newRow("held in place") << 0.F << 0;
}

void ForceFeedbackTest::_detectDirectionTest()
{
    QFETCH(const float, travelPerForce);
    QFETCH(const int, direction);

    const std::unique_ptr<JoystickSettings> settings = makeSettings();
    ForceFeedback forceFeedback(settings.get());
    forceFeedback.detectDirection();
    QVERIFY(!forceFeedback.detecting());

    const auto wheel = std::make_shared<FakeForceOutput::Wheel>();
    wheel->travelPerForce = travelPerForce;
    forceFeedback.setOutput(std::make_unique<FakeForceOutput>(wheel));
    QVERIFY(forceFeedback.available());
    QVERIFY(!forceFeedback.directionKnown());

    forceFeedback.detectDirection();
    QVERIFY(forceFeedback.detecting());
    QTRY_VERIFY_WITH_TIMEOUT(!forceFeedback.detecting(), TestTimeout::mediumMs());
    QCOMPARE(settings->forceFeedbackDirection()->rawValue().toInt(), direction);
    QCOMPARE(forceFeedback.errorText().isEmpty(), direction != 0);
    QVERIFY(!wheel->running);

    // Another axis may turn the other way
    settings->forceFeedbackSteeringAxis()->setRawValue(settings->forceFeedbackSteeringAxis()->rawValue().toInt() + 1);
    QVERIFY(!forceFeedback.directionKnown());
}

void ForceFeedbackTest::_previewTest()
{
    const std::unique_ptr<JoystickSettings> settings = makeSettings();
    ForceFeedback forceFeedback(settings.get());
    const auto wheel = std::make_shared<FakeForceOutput::Wheel>();
    wheel->position = 0.5F;
    forceFeedback.setOutput(std::make_unique<FakeForceOutput>(wheel));

    // Centering with a wrong direction would push outwards
    forceFeedback.startPreview();
    QVERIFY(!forceFeedback.previewing());

    // A positive force turns this wheel to negative positions
    settings->forceFeedbackDirection()->setRawValue(-1);
    forceFeedback.startPreview();
    QVERIFY(forceFeedback.previewing());
    QTRY_VERIFY_WITH_TIMEOUT(wheel->force > 0.F, TestTimeout::mediumMs());

    // Calibrating needs a wheel that moves freely
    forceFeedback.setSuspended(true);
    QVERIFY(!forceFeedback.previewing());
    QVERIFY(!wheel->running);
    QCOMPARE(wheel->force.load(), 0.F);
    forceFeedback.setSuspended(false);
    QVERIFY(!forceFeedback.previewing());
}

void ForceFeedbackTest::_failedOutputTest()
{
    const std::unique_ptr<JoystickSettings> settings = makeSettings();
    settings->forceFeedbackDirection()->setRawValue(1);
    ForceFeedback forceFeedback(settings.get());
    const auto wheel = std::make_shared<FakeForceOutput::Wheel>();
    forceFeedback.setOutput(std::make_unique<FakeForceOutput>(wheel));
    forceFeedback.startPreview();

    expectLogMessage("Joystick.ForceFeedback", QtWarningMsg, QRegularExpression(QStringLiteral("stopped accepting force feedback")));
    wheel->failing = true;
    QTRY_VERIFY_WITH_TIMEOUT(!forceFeedback.available(), TestTimeout::mediumMs());
    verifyExpectedLogMessage();
    QVERIFY(!forceFeedback.previewing());
    QVERIFY(!forceFeedback.errorText().isEmpty());
}
