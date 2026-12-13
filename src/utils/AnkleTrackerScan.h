#pragma once

#include <openvr.h>
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <string>
#include <vector>

namespace advsettings
{
struct AnkleTrackerDevice
{
    int32_t index = -1;
    std::string serial;
    std::string model;
    std::string type;
    bool generic = false;

    bool operator==( const AnkleTrackerDevice& ) const = default;
};

// Keep the identity shown in the UI and the current OpenVR index sent to
// the driver in the same snapshot. Indices may change on every reconnect.
struct AnkleTrackerScan
{
    std::vector<AnkleTrackerDevice> devices;
    AnkleTrackerDevice waist, left, right;

    bool operator==( const AnkleTrackerScan& ) const = default;

    template <typename System>
    static AnkleTrackerScan read( System* system,
                                  const std::string& waistSerial,
                                  const std::string& leftSerial,
                                  const std::string& rightSerial )
    {
        AnkleTrackerScan scan;
        if ( !system ) return scan;

        for ( vr::TrackedDeviceIndex_t i = 1; i < vr::k_unMaxTrackedDeviceCount; ++i )
        {
            if ( !system->IsTrackedDeviceConnected( i ) ) continue;
            const auto cls = system->GetTrackedDeviceClass( i );
            const bool generic = cls == vr::TrackedDeviceClass_GenericTracker;
            if ( !generic && cls != vr::TrackedDeviceClass_Controller ) continue;

            auto property = [&]( vr::ETrackedDeviceProperty prop ) -> std::string {
                vr::ETrackedPropertyError error = vr::TrackedProp_Success;
                char buf[vr::k_unMaxPropertyStringSize];
                const auto len = system->GetStringTrackedDeviceProperty(
                    i, prop, buf, static_cast<uint32_t>( sizeof( buf ) ), &error );
                if ( error != vr::TrackedProp_Success || len < 2 || len > sizeof( buf )
                     || buf[len - 1] != '\0' ) return {};
                return std::string( buf, len - 1 );
            };
            auto& device = scan.devices.emplace_back();
            device.index = static_cast<int32_t>( i );
            device.generic = generic;
            device.serial = property( vr::Prop_SerialNumber_String );
            device.model = property( vr::Prop_ModelNumber_String );
            device.type = property( vr::Prop_ControllerType_String );
            std::transform( device.type.begin(), device.type.end(), device.type.begin(),
                            []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
        }

        // Never replace a temporarily missing explicit serial with another
        // tracker of the same model or role. Reserve manual devices before Auto.
        auto resolve = [&]( const std::string& serial, const char* role ) -> AnkleTrackerDevice {
            for ( const auto& d : scan.devices )
            {
                if ( !serial.empty() )
                {
                    if ( d.serial == serial ) return d;
                }
                else if ( d.generic && d.type.find( role ) != std::string::npos
                          && ( d.serial.empty() || ( d.serial != waistSerial
                              && d.serial != leftSerial && d.serial != rightSerial ) ) )
                {
                    return d;
                }
            }
            return {};
        };
        scan.waist = resolve( waistSerial, "waist" );
        scan.left = resolve( leftSerial, "left_foot" );
        scan.right = resolve( rightSerial, "right_foot" );
        return scan;
    }
};
} // namespace advsettings
