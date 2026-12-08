#pragma once

#include <QString>
#include <array>
#include <chrono>
#include <openvr.h>
#include <string>

namespace advsettings
{
class AnkleTrackerOverlay
{
public:
    AnkleTrackerOverlay() = default;
    ~AnkleTrackerOverlay();

    AnkleTrackerOverlay( const AnkleTrackerOverlay& ) = delete;
    AnkleTrackerOverlay& operator=( const AnkleTrackerOverlay& ) = delete;

    // Show/hide overlays and configure which slot/serial is currently being previewed.
    // `pickingSlot`: "" (none), "waist", "left_foot", "right_foot"
    void setActive( bool visible,
                    const std::string& pickingSlot,
                    const std::string& highlightedSerial );

    // Update 3D billboarded positions and refresh card textures when status/selection changes.
    void tick( const vr::TrackedDevicePose_t* standingPoses,
               const std::string& waistSerial,
               const std::string& leftFootSerial,
               const std::string& rightFootSerial );

    void destroyAll();

    bool isVisible() const { return m_visible; }

private:
    struct SlotOverlay
    {
        vr::VROverlayHandle_t handle = vr::k_ulOverlayHandleInvalid;
        bool shown = false;
        std::string lastSignature;
        float lastWidth = 0.0f;
    };

    void ensureOverlay( vr::TrackedDeviceIndex_t idx );
    void hideAll();

    bool m_visible = false;
    std::string m_pickingSlot;
    std::string m_highlightedSerial;

    std::array<SlotOverlay, vr::k_unMaxTrackedDeviceCount> m_overlays{};
    std::chrono::steady_clock::time_point m_lastTextureCheck{};
    bool m_hasTextureCheck = false;
    bool m_forceTextureRefresh = false;
};

} // namespace advsettings
