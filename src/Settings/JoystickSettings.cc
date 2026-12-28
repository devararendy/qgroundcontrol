/****************************************************************************
 *
 * (c) 2009-2024 QGROUNDCONTROL PROJECT <http://www.qgroundcontrol.org>
 *
 * QGroundControl is licensed according to the terms in the file
 * COPYING.md in the root of the source code directory.
 *
 ****************************************************************************/

#include "JoystickSettings.h"

JoystickSettings::JoystickSettings(const QString& joystickName, int axisCount, int buttonCount, QObject* parent)
    : SettingsGroup("Joystick", settingsGroupName(joystickName), parent)
    , _joystickName(joystickName)
    , _axisCount(axisCount)
    , _buttonCount(buttonCount)
{}

QString JoystickSettings::settingsGroupName(const QString& joystickName)
{
    return QStringLiteral("JoystickSettingsV2/%1").arg(joystickName);
}

DECLARE_SETTINGSFACT(JoystickSettings, calibrated)
DECLARE_SETTINGSFACT(JoystickSettings, rawJoystick)
DECLARE_SETTINGSFACT(JoystickSettings, circleCorrection)
DECLARE_SETTINGSFACT(JoystickSettings, useDeadband)
DECLARE_SETTINGSFACT(JoystickSettings, negativeThrust)
DECLARE_SETTINGSFACT(JoystickSettings, throttleSmoothing)
DECLARE_SETTINGSFACT(JoystickSettings, axisFrequencyHz)
DECLARE_SETTINGSFACT(JoystickSettings, buttonFrequencyHz)
DECLARE_SETTINGSFACT(JoystickSettings, throttleModeCenterZero)
DECLARE_SETTINGSFACT(JoystickSettings, transmitterMode)
DECLARE_SETTINGSFACT(JoystickSettings, exponentialPct)
DECLARE_SETTINGSFACT(JoystickSettings, enableManualControlPitchExtension)
DECLARE_SETTINGSFACT(JoystickSettings, enableManualControlRollExtension)
DECLARE_SETTINGSFACT(JoystickSettings, additionalAxesFunction)
DECLARE_SETTINGSFACT(JoystickSettings, enableAdditionalAxis1)
DECLARE_SETTINGSFACT(JoystickSettings, enableAdditionalAxis2)
DECLARE_SETTINGSFACT(JoystickSettings, enableAdditionalAxis3)
DECLARE_SETTINGSFACT(JoystickSettings, enableAdditionalAxis4)
DECLARE_SETTINGSFACT(JoystickSettings, enableAdditionalAxis5)
DECLARE_SETTINGSFACT(JoystickSettings, enableAdditionalAxis6)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackEnabled)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackDirection)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackSteeringAxis)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackStrength)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackCentering)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackDamping)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackCornering)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackTerrain)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackFullSpeed)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackTerrainThreshold)
DECLARE_SETTINGSFACT(JoystickSettings, forceFeedbackTelemetryRate)
