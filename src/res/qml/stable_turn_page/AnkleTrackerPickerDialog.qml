import QtQuick 2.7
import QtQuick.Controls.Basic
import QtQuick.Layouts 1.3
import ovras.advsettings 1.0
import "../common"

MyDialogOkCancelPopup {
    id: trackerPickerDialog
    dialogTitle: qsTr("Select Tracker")
    dialogWidth: 740
    dialogHeight: 330

    property var acceptCallback: null
    property var deviceChoices: []
    property string currentSlotRole: ""

    dialogContentItem: ColumnLayout {
        spacing: 14

        MyText {
            Layout.topMargin: 12
            Layout.leftMargin: 16
            Layout.rightMargin: 16
            Layout.fillWidth: true
            wrapMode: Text.WordWrap
            color: "#9ec5fe"
            text: qsTr("VR labels showing model, serial, battery & tracking status are now floating above your trackers. Change the selection below to highlight the matching tracker in VR.")
        }

        RowLayout {
            Layout.leftMargin: 16
            Layout.rightMargin: 16
            spacing: 10

            MyText {
                text: qsTr("Tracker")
            }

            MyComboBox {
                id: trackerComboBox
                Layout.fillWidth: true
                model: [qsTr("Auto (SteamVR Role)")]
                onCurrentIndexChanged: {
                    if (trackerPickerDialog.visible && currentIndex >= 0
                            && currentIndex < trackerPickerDialog.deviceChoices.length) {
                        var serial = trackerPickerDialog.deviceChoices[currentIndex].serial
                        MoveCenterTabController.setAnkleTrackerIdentifyHighlight(serial)
                    }
                }
            }

            MyPushButton {
                Layout.preferredWidth: 110
                text: qsTr("Refresh")
                onClicked: trackerPickerDialog.reloadChoices(trackerPickerDialog.selectedSerial())
            }
        }
    }

    function selectedSerial() {
        if (trackerComboBox.currentIndex >= 0
                && trackerComboBox.currentIndex < deviceChoices.length) {
            return deviceChoices[trackerComboBox.currentIndex].serial
        }
        return ""
    }

    function reloadChoices(targetSerial) {
        var choices = MoveCenterTabController.getAnkleTrackerChoices()
        deviceChoices = choices
        var labels = []
        var matchIndex = 0
        for (var i = 0; i < choices.length; ++i) {
            labels.push(choices[i].label)
            if (targetSerial.length > 0 && choices[i].serial === targetSerial) {
                matchIndex = i
            }
        }
        trackerComboBox.model = labels
        trackerComboBox.currentIndex = matchIndex
        MoveCenterTabController.beginAnkleTrackerIdentify(
            currentSlotRole,
            matchIndex < choices.length ? choices[matchIndex].serial : ""
        )
    }

    onClosed: {
        MoveCenterTabController.endAnkleTrackerIdentify()
        if (okClicked && acceptCallback) {
            acceptCallback(selectedSerial())
        }
        acceptCallback = null
        currentSlotRole = ""
    }

    function openPicker(title, slotRole, currentSerial, acceptedCallback) {
        dialogTitle = title
        currentSlotRole = slotRole
        acceptCallback = acceptedCallback
        reloadChoices(currentSerial || "")
        open()
    }
}
