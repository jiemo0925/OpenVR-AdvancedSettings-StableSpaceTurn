import QtQuick 2.7
import QtQuick.Controls.Basic
import QtQuick.Layouts 1.3
import ovras.advsettings 1.0
import "../common"

SettingsGroupBox {
    id: stableTurnGroup
    Layout.fillWidth: true
    title: qsTr("Stable Turn and OneClick")

    RowLayout {
        anchors.fill: parent
        spacing: 12

        MyText { text: qsTr("Stable Turn (°/s)") }
        MyTextField {
            Layout.preferredWidth: 96
            keyBoardUID: 158
            text: String(MoveCenterTabController.stableTurnRate)
            function onInputEvent(input) {
                MoveCenterTabController.stableTurnRate = Number(input)
                text = Qt.binding(function() { return String(MoveCenterTabController.stableTurnRate) })
            }
        }
        Item { Layout.fillWidth: true }
        MyText { text: qsTr("OneClick angle (°)") }
        MyTextField {
            Layout.preferredWidth: 96
            keyBoardUID: 160
            text: String(MoveCenterTabController.oneClickTurnAngle)
            function onInputEvent(input) {
                MoveCenterTabController.oneClickTurnAngle = Number(input)
                text = Qt.binding(function() { return String(MoveCenterTabController.oneClickTurnAngle) })
            }
        }
        MyText { text: qsTr("Duration (s)") }
        MyTextField {
            Layout.preferredWidth: 96
            keyBoardUID: 159
            text: String(MoveCenterTabController.stableTurnDuration)
            function onInputEvent(input) {
                MoveCenterTabController.stableTurnDuration = Number(input)
                text = Qt.binding(function() { return String(MoveCenterTabController.stableTurnDuration) })
            }
        }
    }
}
