import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls
import QGroundControl.FactControls

ColumnLayout {
    id: root

    required property var joystick

    readonly property var _settings: joystick.settings
    readonly property var _forceFeedback: joystick.forceFeedback
    readonly property bool _busy: _forceFeedback.detecting || _forceFeedback.previewing
    readonly property real _textWidth: ScreenTools.defaultFontPixelWidth * 60

    spacing: ScreenTools.defaultFontPixelHeight / 2

    component HelpText: QGCLabel {
        Layout.fillWidth: true
        Layout.preferredWidth: root._textWidth
        wrapMode: Text.WordWrap
    }

    HelpText {
        text: qsTr("Lets you feel the vehicle through the steering wheel, using its telemetry. Apart from the tests " +
                   "below, the wheel only moves while this joystick is controlling a vehicle. The force fades out " +
                   "when telemetry is lost.")
    }

    HelpText {
        objectName: "joystickForceFeedback_error"
        color: qgcPal.warningText
        visible: text !== ""
        text: root._forceFeedback.errorText
    }

    HelpText {
        objectName: "joystickForceFeedback_direction"
        text: root._forceFeedback.detecting ?
                  qsTr("Testing. Keep your hands off the wheel...") :
                  root._forceFeedback.directionKnown ?
                      qsTr("The wheel's direction has been detected.") :
                      qsTr("Detect the wheel's direction first. Let go of the wheel and make sure it can turn freely: " +
                           "it will turn a little each way.")
    }

    RowLayout {
        spacing: ScreenTools.defaultFontPixelWidth

        QGCButton {
            objectName: "joystickForceFeedback_detect"
            text: qsTr("Detect Direction")
            enabled: root._forceFeedback.available && !root._busy

            onClicked: root._forceFeedback.detectDirection()
        }

        QGCButton {
            objectName: "joystickForceFeedback_preview"
            text: root._forceFeedback.previewing ? qsTr("Stop") : qsTr("Try Effects")
            enabled: root._forceFeedback.available && root._forceFeedback.directionKnown && !root._forceFeedback.detecting

            onClicked: root._forceFeedback.previewing ? root._forceFeedback.stopPreview() : root._forceFeedback.startPreview()
        }
    }

    FactCheckBoxSlider {
        objectName: "joystickForceFeedback_enable"
        Layout.fillWidth: true
        text: fact.label
        fact: root._settings.forceFeedbackEnabled
        enabled: root._forceFeedback.directionKnown
    }

    Repeater {
        model: [
            { fact: root._settings.forceFeedbackStrength, help: qsTr("Limits all effects together. Start low.") },
            { fact: root._settings.forceFeedbackCentering, help: qsTr("Turns the wheel back to the center, more strongly at speed.") },
            { fact: root._settings.forceFeedbackDamping, help: qsTr("Resists fast movements. Increase it if the wheel swings back and forth.") },
            { fact: root._settings.forceFeedbackCornering, help: qsTr("Makes the wheel heavier while the vehicle turns.") },
            { fact: root._settings.forceFeedbackTerrain, help: qsTr("Shakes the wheel with the vibration the vehicle measures.") },
            { fact: root._settings.forceFeedbackTerrainThreshold, help: qsTr("Hides vibration from the motor. Increase it if the wheel shakes on smooth ground.") },
            { fact: root._settings.forceFeedbackFullSpeed, help: qsTr("Speed at which centering is strongest.") },
            { fact: root._settings.forceFeedbackTelemetryRate, help: qsTr("0 keeps the vehicle's own rate. A higher rate reacts faster but needs a faster link.") },
            { fact: root._settings.forceFeedbackSteeringAxis, help: qsTr("Axis number of the wheel. Changing it requires detecting the direction again.") }
        ]

        ColumnLayout {
            required property var modelData

            Layout.fillWidth: true
            spacing: 0

            FactTextFieldSlider {
                Layout.fillWidth: true
                label: fact.label
                fact: modelData.fact
                textFieldPreferredWidth: ScreenTools.defaultFontPixelWidth * 14
            }

            HelpText {
                font.pointSize: ScreenTools.smallFontPointSize
                text: modelData.help
            }
        }
    }

    QGCPalette { id: qgcPal }

    Component.onDestruction: root._forceFeedback.stopPreview()
}
