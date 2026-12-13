#include "../../src/utils/AnkleTrackerScan.h"
#include <array>
#include <cstring>
#include <stdexcept>

namespace
{
struct FakeSystem
{
    struct Device
    {
        std::string serial, model, type;
        vr::ETrackedDeviceClass cls = vr::TrackedDeviceClass_Invalid;
    };
    std::array<Device, vr::k_unMaxTrackedDeviceCount> devices{};
    bool IsTrackedDeviceConnected( unsigned i ) const
    {
        return devices[i].cls != vr::TrackedDeviceClass_Invalid;
    }
    auto GetTrackedDeviceClass( unsigned i ) const { return devices[i].cls; }
    uint32_t GetStringTrackedDeviceProperty( unsigned i, vr::ETrackedDeviceProperty prop,
                                              char* buf, uint32_t size,
                                              vr::ETrackedPropertyError* error ) const
    {
        const auto& d = devices[i];
        const auto& value = prop == vr::Prop_SerialNumber_String ? d.serial
                            : prop == vr::Prop_ModelNumber_String ? d.model : d.type;
        if ( value.empty() || value.size() >= size )
        {
            *error = vr::TrackedProp_NotYetAvailable;
            return 0;
        }
        std::memcpy( buf, value.c_str(), value.size() + 1 );
        return static_cast<uint32_t>( value.size() + 1 );
    }
};

void check( bool success, const char* message )
{
    if ( !success ) throw std::runtime_error( message );
}
} // namespace

int main()
{
    using advsettings::AnkleTrackerScan;
    constexpr auto tracker = vr::TrackedDeviceClass_GenericTracker;
    FakeSystem system;
    auto scan = [&] { return AnkleTrackerScan::read( &system, "W", "L", "R" ); };
    const auto start = scan();
    check( start.waist.index == -1 && start.left.index == -1 && start.right.index == -1,
           "No devices at overlay startup" );
    system.devices[2] = { "Other", "Vive", "vive_tracker_waist", tracker };
    system.devices[3] = { "", "Vive", "", tracker };
    check( scan().waist.index == -1, "Do not replace an offline manual assignment" );
    system.devices[3].serial = "W";
    const auto waistOnly = scan();
    check( waistOnly != start && waistOnly.waist.index == 3 && waistOnly.left.index == -1,
           "Serial arriving late must restore the saved waist" );
    system.devices[8] = { "R", "Vive", "", tracker };
    system.devices[9] = { "L", "", "", tracker };
    const auto connected = scan();
    check( connected.left.index == 9 && connected.right.index == 8, "Match by serial in any order" );
    system.devices[9].model = "Vive";
    const auto ready = scan();
    check( ready != connected && ready == scan(), "Notify once when model becomes available" );
    system.devices[9] = {};
    check( scan().left.index == -1, "Drop disconnected indices" );
    system.devices[9] = { "Other2", "Vive", "vive_tracker_left_foot", tracker };
    system.devices[5] = { "L", "Vive", "", tracker };
    const auto rebound = scan();
    check( rebound.left.index == 5 && rebound.left.serial == "L" && rebound != ready,
           "Recover by serial even when the old index was reused" );
    std::swap( system.devices[5], system.devices[8] );
    check( scan().left.index == 8 && scan().right.index == 5, "Reordered devices after restart" );

    auto mixed = [&] { return AnkleTrackerScan::read( &system, "W", "", "" ); };
    check( mixed().left.index == 9 && mixed().right.index == -1, "Mixed manual and auto slots" );
    system.devices[3].type = "vive_tracker_right_foot";
    check( mixed().right.index == -1, "Auto must not reuse a manually assigned tracker" );
    system.devices[5].type = "VIVE_TRACKER_RIGHT_FOOT";
    check( mixed().right.index == 5, "Resolve the SteamVR role when it becomes available" );
    system.devices[5].cls = vr::TrackedDeviceClass_Controller;
    check( mixed().right.index == -1 && scan().right.index == 5, "Keep manual controller support" );
    return 0;
}
