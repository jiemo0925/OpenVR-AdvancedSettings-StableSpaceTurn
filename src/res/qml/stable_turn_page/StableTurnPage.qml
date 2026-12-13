import QtQuick 2.7
import QtQuick.Controls.Basic
import QtQuick.Layouts 1.3
import ovras.advsettings 1.0
import "../common"
import "../rotation_page"

MyStackViewPage {
    headerText: qsTr("Stable Turn & Ankle Stabilizer")

    readonly property int groupBoxRowHeight: 44

    content: ColumnLayout {
        spacing: 8

        // 1. Existing Stable Turn (Hold) & OneClick settings moved to dedicated page
        StableTurnGroupBox {
            rowHeight: groupBoxRowHeight
        }

        // 2. Ankle Stabilizer master toggle, status, triggers and lock policy
        SettingsGroupBox {
            Layout.fillWidth: true
            rowHeight: groupBoxRowHeight
            title: qsTr("Ankle Stabilizer (Driver Hook)")

            ColumnLayout {
                anchors.fill: parent
                spacing: 0

                // Row 1: Master toggle + live driver & tracker telemetry
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyToggleButton {
                        id: ankleEnableToggle
                        text: qsTr("Enable Ankle Stabilizer")
                        checked: MoveCenterTabController.ankleLockEnabled
                        onToggled: MoveCenterTabController.ankleLockEnabled = checked
                    }

                    Item { Layout.fillWidth: true }

                    Rectangle {
                        width: 10
                        height: 10
                        radius: 5
                        color: MoveCenterTabController.ankleDriverConnected ? "#3dd68c" : "#e55353"
                    }

                    MyText {
                        text: MoveCenterTabController.ankleStatusSummary.length > 0
                              ? MoveCenterTabController.ankleStatusSummary
                              : qsTr("Driver Not Loaded")
                        color: MoveCenterTabController.ankleDriverConnected ? "#b8e6cf" : "#e6a1a1"
                    }
                }

                LineSeparator {}

                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText { text: qsTr("Tracker Driver") }

                    MyComboBox {
                        objectName: "ankleDriverCombo"
                        Layout.preferredWidth: 210
                        model: ["SteamVR", "OpenHouse"]
                        currentIndex: MoveCenterTabController.ankleDriverMode
                        onActivated: function(index) {
                            MoveCenterTabController.ankleDriverMode = index
                        }
                    }

                    MyText {
                        Layout.fillWidth: true
                        color: "#b2bdca"
                        font.pointSize: 14
                        elide: Text.ElideRight
                        text: qsTr("Match your installed driver. Only affects ankle stabilization.")
                    }
                }

                LineSeparator {}

                // Row 2: Trigger sources (StableTurn/OneClick, SmoothTurn, SpaceTurn)
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 16

                    MyText {
                        text: qsTr("Trigger Sources")
                        color: "#8b929a"
                    }

                    MyToggleButton {
                        text: qsTr("StableTurn / OneClick")
                        checked: MoveCenterTabController.ankleTriggerStableTurn
                        onToggled: MoveCenterTabController.ankleTriggerStableTurn = checked
                    }

                    MyToggleButton {
                        text: qsTr("Smooth Turn")
                        checked: MoveCenterTabController.ankleTriggerSmoothTurn
                        onToggled: MoveCenterTabController.ankleTriggerSmoothTurn = checked
                    }

                    MyToggleButton {
                        text: qsTr("Space Turn (Hand)")
                        checked: MoveCenterTabController.ankleTriggerSpaceTurn
                        onToggled: MoveCenterTabController.ankleTriggerSpaceTurn = checked
                    }

                    Item { Layout.fillWidth: true }
                }

                LineSeparator {}

                // Row 3: Pure horizontal auto-detect trigger
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyToggleButton {
                        text: qsTr("Auto-Detect Pure Horizontal Space Yaw (Ignore Pitch/Roll)")
                        checked: MoveCenterTabController.ankleTriggerAutoDetect
                        onToggled: MoveCenterTabController.ankleTriggerAutoDetect = checked
                    }

                    Item { Layout.fillWidth: true }
                }

                LineSeparator {}

                // Row 4: Lock foot policy + anti-drift algorithm mode
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText {
                        text: qsTr("Lock Foot")
                    }

                    MyComboBox {
                        id: footPolicyCombo
                        Layout.preferredWidth: 320
                        model: [
                            qsTr("Same Side (Left Turn -> Left Foot)"),
                            qsTr("Opposite Side (Left Turn -> Right Foot)"),
                            qsTr("Both Feet")
                        ]
                        currentIndex: MoveCenterTabController.ankleFootPolicy
                        onActivated: function(index) {
                            MoveCenterTabController.ankleFootPolicy = index
                        }
                    }

                    VerticalSeparator {}

                    MyText {
                        text: qsTr("Mode")
                    }

                    MyComboBox {
                        id: filterModeCombo
                        Layout.fillWidth: true
                        model: [
                            qsTr("Lift-Gated Lock Only"),
                            qsTr("Low-Pass Damping Only"),
                            qsTr("Combo: Damping + Lift Unlock")
                        ]
                        // Setting values are 1..3
                        currentIndex: Math.max(0, Math.min(2, MoveCenterTabController.ankleFilterMode - 1))
                        onActivated: function(index) {
                            MoveCenterTabController.ankleFilterMode = index + 1
                        }
                    }
                }
            }
        }

        // 3. Manual / Auto Tracker Assignment with in-VR floating label preview
        SettingsGroupBox {
            Layout.fillWidth: true
            rowHeight: groupBoxRowHeight
            title: qsTr("Tracker Assignment (Manual / Auto)")

            ColumnLayout {
                anchors.fill: parent
                spacing: 0

                // Row 0: Toggle persistent VR labels
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyToggleButton {
                        text: qsTr("Show Tracker Model & Status Labels in VR")
                        checked: MoveCenterTabController.ankleShowTrackerLabels
                        onToggled: MoveCenterTabController.ankleShowTrackerLabels = checked
                    }

                    Item { Layout.fillWidth: true }

                    MyText {
                        color: "#8b929a"
                        text: qsTr("Auto-shows while picking")
                    }
                }

                LineSeparator {}

                // Row 1: Waist tracker
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 10

                    MyText {
                        text: qsTr("Waist Tracker")
                        Layout.preferredWidth: 180
                    }

                    MyText {
                        Layout.fillWidth: true
                        elide: Text.ElideRight
                        color: MoveCenterTabController.ankleWaistConnected ? "#ffffff" : "#9aa3ad"
                        text: MoveCenterTabController.ankleWaistDeviceDisplay
                    }

                    MyPushButton {
                        Layout.preferredWidth: 110
                        text: qsTr("Select...")
                        onClicked: ankleTrackerPicker.openPicker(
                            qsTr("Select Waist Tracker"),
                            "waist",
                            MoveCenterTabController.ankleWaistDevice,
                            function(serial) { MoveCenterTabController.ankleWaistDevice = serial }
                        )
                    }

                    MyPushButton {
                        Layout.preferredWidth: 84
                        text: qsTr("Auto")
                        enabled: MoveCenterTabController.ankleWaistDevice.length > 0
                        onClicked: MoveCenterTabController.ankleWaistDevice = ""
                    }
                }

                LineSeparator {}

                // Row 2: Left Foot tracker
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 10

                    MyText {
                        text: qsTr("Left Foot Tracker")
                        Layout.preferredWidth: 180
                    }

                    MyText {
                        Layout.fillWidth: true
                        elide: Text.ElideRight
                        color: MoveCenterTabController.ankleLeftFootConnected ? "#ffffff" : "#9aa3ad"
                        text: MoveCenterTabController.ankleLeftFootDeviceDisplay
                    }

                    MyPushButton {
                        Layout.preferredWidth: 110
                        text: qsTr("Select...")
                        onClicked: ankleTrackerPicker.openPicker(
                            qsTr("Select Left Foot Tracker"),
                            "left_foot",
                            MoveCenterTabController.ankleLeftFootDevice,
                            function(serial) { MoveCenterTabController.ankleLeftFootDevice = serial }
                        )
                    }

                    MyPushButton {
                        Layout.preferredWidth: 84
                        text: qsTr("Auto")
                        enabled: MoveCenterTabController.ankleLeftFootDevice.length > 0
                        onClicked: MoveCenterTabController.ankleLeftFootDevice = ""
                    }
                }

                LineSeparator {}

                // Row 3: Right Foot tracker
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 10

                    MyText {
                        text: qsTr("Right Foot Tracker")
                        Layout.preferredWidth: 180
                    }

                    MyText {
                        Layout.fillWidth: true
                        elide: Text.ElideRight
                        color: MoveCenterTabController.ankleRightFootConnected ? "#ffffff" : "#9aa3ad"
                        text: MoveCenterTabController.ankleRightFootDeviceDisplay
                    }

                    MyPushButton {
                        Layout.preferredWidth: 110
                        text: qsTr("Select...")
                        onClicked: ankleTrackerPicker.openPicker(
                            qsTr("Select Right Foot Tracker"),
                            "right_foot",
                            MoveCenterTabController.ankleRightFootDevice,
                            function(serial) { MoveCenterTabController.ankleRightFootDevice = serial }
                        )
                    }

                    MyPushButton {
                        Layout.preferredWidth: 84
                        text: qsTr("Auto")
                        enabled: MoveCenterTabController.ankleRightFootDevice.length > 0
                        onClicked: MoveCenterTabController.ankleRightFootDevice = ""
                    }
                }
            }
        }

        // 4. Ankle Stabilizer fine-tuning parameters
        SettingsGroupBox {
            Layout.fillWidth: true
            rowHeight: groupBoxRowHeight
            title: qsTr("Ankle Stabilizer Tuning")

            ColumnLayout {
                anchors.fill: parent
                spacing: 0

                // Row 1: Damping tau + speed-adaptive toggle
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText {
                        text: qsTr("Damping τ (s)")
                        Layout.preferredWidth: 210
                    }

                    MySlider {
                        Layout.fillWidth: true
                        from: 0.2
                        to: 2.5
                        stepSize: 0.1
                        value: MoveCenterTabController.ankleTauDamp
                        onMoved: MoveCenterTabController.ankleTauDamp = Number(value.toFixed(1))
                    }

                    MyText {
                        Layout.preferredWidth: 64
                        horizontalAlignment: Text.AlignRight
                        text: MoveCenterTabController.ankleTauDamp.toFixed(1) + "s"
                    }

                    VerticalSeparator {}

                    MyToggleButton {
                        text: qsTr("Speed-Adaptive")
                        checked: MoveCenterTabController.ankleSpeedAdaptive
                        onToggled: MoveCenterTabController.ankleSpeedAdaptive = checked
                    }
                }

                LineSeparator {}

                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText {
                        text: qsTr("Max Correction (°)")
                        Layout.preferredWidth: 210
                    }

                    MySlider {
                        objectName: "ankleMaxCorrectionSlider"
                        Layout.fillWidth: true
                        from: 10
                        to: 180
                        stepSize: 1
                        value: MoveCenterTabController.ankleMaxCorrectionDeg
                        onMoved: MoveCenterTabController.ankleMaxCorrectionDeg = Math.round(value)
                    }

                    MyText {
                        Layout.preferredWidth: 64
                        horizontalAlignment: Text.AlignRight
                        text: MoveCenterTabController.ankleMaxCorrectionDeg + "°"
                    }

                    MyPushButton {
                        Layout.preferredWidth: 120
                        text: qsTr("Reset")
                        onClicked: MoveCenterTabController.ankleMaxCorrectionDeg = 90
                    }
                }

                LineSeparator {}

                // Row 3: Stop timeout fallback
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText {
                        text: qsTr("Stop Fallback Timeout (s)")
                        Layout.preferredWidth: 210
                    }

                    MySlider {
                        Layout.fillWidth: true
                        from: 0.5
                        to: 3.5
                        stepSize: 0.1
                        value: MoveCenterTabController.ankleStopTimeout
                        onMoved: MoveCenterTabController.ankleStopTimeout = Number(value.toFixed(1))
                    }

                    MyText {
                        Layout.preferredWidth: 64
                        horizontalAlignment: Text.AlignRight
                        text: MoveCenterTabController.ankleStopTimeout.toFixed(1) + "s"
                    }
                }

                LineSeparator {}

                // Row 4: Lift height threshold
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText {
                        text: qsTr("Foot Lift Height (cm)")
                        Layout.preferredWidth: 210
                    }

                    MySlider {
                        Layout.fillWidth: true
                        from: 2.0
                        to: 15.0
                        stepSize: 0.5
                        value: MoveCenterTabController.ankleLiftThresholdCm
                        onMoved: MoveCenterTabController.ankleLiftThresholdCm = Number(value.toFixed(1))
                    }

                    MyText {
                        Layout.preferredWidth: 64
                        horizontalAlignment: Text.AlignRight
                        text: MoveCenterTabController.ankleLiftThresholdCm.toFixed(1) + "cm"
                    }
                }

                LineSeparator {}

                // Row 5: Auto-detect yaw speed threshold
                RowLayout {
                    Layout.preferredHeight: groupBoxRowHeight
                    Layout.fillWidth: true
                    spacing: 12

                    MyText {
                        text: qsTr("Auto-Detect Speed (°/s)")
                        Layout.preferredWidth: 210
                    }

                    MySlider {
                        Layout.fillWidth: true
                        from: 4.0
                        to: 60.0
                        stepSize: 1.0
                        value: MoveCenterTabController.ankleAutoDetectMinDegPerSec
                        onMoved: MoveCenterTabController.ankleAutoDetectMinDegPerSec = Math.round(value)
                    }

                    MyText {
                        Layout.preferredWidth: 64
                        horizontalAlignment: Text.AlignRight
                        text: Math.round(MoveCenterTabController.ankleAutoDetectMinDegPerSec) + "°/s"
                    }
                }
            }
        }

        Item {
            Layout.fillHeight: true
        }
    }

    AnkleTrackerPickerDialog {
        id: ankleTrackerPicker
    }
}
