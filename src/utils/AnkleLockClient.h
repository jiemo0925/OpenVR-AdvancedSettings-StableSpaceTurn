#pragma once

#include "../../shared/AnkleYawFilter.h"
#include "../../shared/StableSTAnkleIPC.h"
#include "AnkleTrackerScan.h"

#include <chrono>
#include <cstdint>
#include <openvr.h>
#include <string>

namespace advsettings
{
struct AnkleLockFrameInput
{
    bool enabled = false;
    bool lockLeft = false;
    bool lockRight = false;
    stablest::AnkleDriverMode driverMode = stablest::AnkleDriverMode::SteamVR;
    stablest::AnkleFilterMode filterMode = stablest::AnkleFilterMode::ComboDampedLift;
    bool speedAdaptiveDamping = true;
    float turnAngularSpeedRad = 0.0f;
    float tauDampSeconds = 1.0f;
    float stopTimeoutSeconds = 1.8f;
    float liftThresholdMeters = 0.06f;
    float maxCorrectionRad = static_cast<float>( stablest::k_defaultCorrectionLimitRad );
    float upVecRaw[3] = { 0.0f, 1.0f, 0.0f };
    float floorOffsetRaw = 0.0f;
    bool hasFloorBasis = false;

    // Optional manual tracker serial overrides (empty = Auto by SteamVR role)
    std::string waistSerialOverride;
    std::string leftFootSerialOverride;
    std::string rightFootSerialOverride;
};

struct AnkleLockTelemetry
{
    bool trackersChanged = false;
    bool driverConnected = false;
    bool hasWaistTracker = false;
    bool hasLeftFootTracker = false;
    bool hasRightFootTracker = false;
    float leftCorrectionDeg = 0.0f;
    float rightCorrectionDeg = 0.0f;
    uint8_t leftState = 0;
    uint8_t rightState = 0;
};

class AnkleLockClient
{
public:
    AnkleLockClient() = default;
    ~AnkleLockClient();

    AnkleLockClient( const AnkleLockClient& ) = delete;
    AnkleLockClient& operator=( const AnkleLockClient& ) = delete;

    void init();
    void shutdown();

    void writeFrame( const AnkleLockFrameInput& input );
    AnkleLockTelemetry telemetry() const { return m_telemetry; }
    const AnkleTrackerScan& trackers() const { return m_trackers; }

private:
    void refreshTrackerRoles( std::chrono::steady_clock::time_point now,
                              const std::string& waistSerial,
                              const std::string& leftFootSerial,
                              const std::string& rightFootSerial );

    void* m_shmHandle = nullptr;
    stablest::AnkleLockIPC* m_ipc = nullptr;

    uint32_t m_heartbeat = 0;
    uint32_t m_lastDriverHeartbeat = 0;
    std::chrono::steady_clock::time_point m_lastDriverHeartbeatTime{};
    bool m_hasDriverHeartbeat = false;

    std::chrono::steady_clock::time_point m_lastRoleScanTime{};
    bool m_hasRoleScan = false;
    AnkleTrackerScan m_trackers;
    std::string m_lastWaistSerial;
    std::string m_lastLeftFootSerial;
    std::string m_lastRightFootSerial;

    AnkleLockTelemetry m_telemetry{};
};

} // namespace advsettings
