#include "AnkleLockClient.h"

#ifdef _WIN32
#    define WIN32_LEAN_AND_MEAN
#    define NOMINMAX
#    include <windows.h>
#endif

#include <utility>
#include <cstring>
#include <string>

namespace advsettings
{

AnkleLockClient::~AnkleLockClient()
{
    shutdown();
}

void AnkleLockClient::init()
{
#ifdef _WIN32
    if ( m_ipc != nullptr )
    {
        return;
    }
    HANDLE hMap = CreateFileMappingW( INVALID_HANDLE_VALUE,
                                      nullptr,
                                      PAGE_READWRITE,
                                      0,
                                      static_cast<DWORD>( sizeof( stablest::AnkleLockIPC ) ),
                                      stablest::k_ankleIpcMappingName );
    if ( !hMap )
    {
        return;
    }
    const bool alreadyExisted = ( GetLastError() == ERROR_ALREADY_EXISTS );
    void* view = MapViewOfFile(
        hMap, FILE_MAP_ALL_ACCESS, 0, 0, sizeof( stablest::AnkleLockIPC ) );
    if ( !view )
    {
        CloseHandle( hMap );
        return;
    }
    m_shmHandle = hMap;
    m_ipc = static_cast<stablest::AnkleLockIPC*>( view );
    if ( !alreadyExisted )
    {
        std::memset( m_ipc, 0, sizeof( stablest::AnkleLockIPC ) );
        m_ipc->magic = stablest::k_ankleIpcMagic;
        m_ipc->version = stablest::k_ankleIpcVersion;
        m_ipc->waistDeviceIndex = -1;
        m_ipc->leftFootDeviceIndex = -1;
        m_ipc->rightFootDeviceIndex = -1;
        m_ipc->upVecRaw[1] = 1.0f;
    }
#endif
}

void AnkleLockClient::shutdown()
{
    m_hasRoleScan = false;
#ifdef _WIN32
    if ( m_ipc )
    {
        const uint32_t nextSeq = ( m_ipc->seq + 1u ) | 1u;
        m_ipc->seq = nextSeq;
        MemoryBarrier();
        m_ipc->lockLeft = 0;
        m_ipc->lockRight = 0;
        m_ipc->filterMode = static_cast<uint8_t>( stablest::AnkleFilterMode::Off );
        MemoryBarrier();
        m_ipc->seq = nextSeq + 1u;

        UnmapViewOfFile( m_ipc );
        m_ipc = nullptr;
    }
    if ( m_shmHandle )
    {
        CloseHandle( static_cast<HANDLE>( m_shmHandle ) );
        m_shmHandle = nullptr;
    }
#endif
}

void AnkleLockClient::refreshTrackerRoles(
    std::chrono::steady_clock::time_point now,
    const std::string& waistSerial,
    const std::string& leftFootSerial,
    const std::string& rightFootSerial )
{
    const bool overridesChanged = ( waistSerial != m_lastWaistSerial )
                                  || ( leftFootSerial != m_lastLeftFootSerial )
                                  || ( rightFootSerial != m_lastRightFootSerial );
    if ( !overridesChanged && m_hasRoleScan
         && std::chrono::duration<double>( now - m_lastRoleScanTime ).count() < 0.5 )
    {
        return;
    }
    m_lastRoleScanTime = now;
    m_hasRoleScan = true;
    m_lastWaistSerial = waistSerial;
    m_lastLeftFootSerial = leftFootSerial;
    m_lastRightFootSerial = rightFootSerial;

    auto next = AnkleTrackerScan::read( vr::VRSystem(), waistSerial, leftFootSerial, rightFootSerial );
    if ( next != m_trackers )
    {
        m_trackers = std::move( next );
        m_telemetry.trackersChanged = true;
    }
}

void AnkleLockClient::writeFrame( const AnkleLockFrameInput& input )
{
    m_telemetry.trackersChanged = false;
    const auto now = std::chrono::steady_clock::now();
    refreshTrackerRoles( now,
                         input.waistSerialOverride,
                         input.leftFootSerialOverride,
                         input.rightFootSerialOverride );

    if ( !m_ipc )
    {
        init();
    }

    m_telemetry.hasWaistTracker = ( m_trackers.waist.index >= 0 );
    m_telemetry.hasLeftFootTracker = ( m_trackers.left.index >= 0 );
    m_telemetry.hasRightFootTracker = ( m_trackers.right.index >= 0 );

#ifdef _WIN32
    if ( !m_ipc )
    {
        m_telemetry.driverConnected = false;
        return;
    }

    const uint32_t nextSeq = ( m_ipc->seq + 1u ) | 1u;
    m_ipc->seq = nextSeq;
    MemoryBarrier();

    m_ipc->magic = stablest::k_ankleIpcMagic;
    m_ipc->version = stablest::k_ankleIpcVersion;
    m_ipc->heartbeat = ++m_heartbeat;
    m_ipc->waistDeviceIndex = m_trackers.waist.index;
    m_ipc->leftFootDeviceIndex = m_trackers.left.index;
    m_ipc->rightFootDeviceIndex = m_trackers.right.index;
    m_ipc->lockLeft = ( input.enabled && input.lockLeft ) ? 1u : 0u;
    m_ipc->lockRight = ( input.enabled && input.lockRight ) ? 1u : 0u;
    m_ipc->filterMode = input.enabled
                            ? static_cast<uint8_t>( input.filterMode )
                            : static_cast<uint8_t>( stablest::AnkleFilterMode::Off );
    m_ipc->speedAdaptiveDamping = input.speedAdaptiveDamping ? 1u : 0u;
    m_ipc->turnAngularSpeedRad = input.turnAngularSpeedRad;
    m_ipc->tauDampSeconds = input.tauDampSeconds;
    m_ipc->stopTimeoutSeconds = input.stopTimeoutSeconds;
    m_ipc->liftThresholdMeters = input.liftThresholdMeters;
    m_ipc->maxCorrectionRad = input.maxCorrectionRad;
    m_ipc->upVecRaw[0] = input.upVecRaw[0];
    m_ipc->upVecRaw[1] = input.upVecRaw[1];
    m_ipc->upVecRaw[2] = input.upVecRaw[2];
    m_ipc->floorOffsetRaw = input.floorOffsetRaw;
    m_ipc->hasFloorBasis = input.hasFloorBasis ? 1u : 0u;
    m_ipc->driverMode = input.driverMode;

    MemoryBarrier();
    m_ipc->seq = nextSeq + 1u;

    // Read driver telemetry
    const uint32_t drvHb = m_ipc->driverHeartbeat;
    if ( !m_hasDriverHeartbeat || drvHb != m_lastDriverHeartbeat )
    {
        m_lastDriverHeartbeat = drvHb;
        m_lastDriverHeartbeatTime = now;
        m_hasDriverHeartbeat = true;
    }
    const double sinceDriverSec
        = std::chrono::duration<double>( now - m_lastDriverHeartbeatTime ).count();
    m_telemetry.driverConnected
        = m_hasDriverHeartbeat && ( m_ipc->driverHookActive != 0u ) && ( sinceDriverSec < 0.75 );
    m_telemetry.leftCorrectionDeg = m_ipc->leftCorrectionDeg;
    m_telemetry.rightCorrectionDeg = m_ipc->rightCorrectionDeg;
    m_telemetry.leftState = m_ipc->leftState;
    m_telemetry.rightState = m_ipc->rightState;
#else
    (void)input;
    m_telemetry.driverConnected = false;
#endif
}

} // namespace advsettings
