#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <openvr_driver.h>

#include "../shared/AnkleYawFilter.h"
#include "../shared/StableSTAnkleIPC.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <mutex>
#include <optional>

namespace
{
using Clock = std::chrono::steady_clock;
using TrackedDevicePoseUpdatedFn = void ( * )( vr::IVRServerDriverHost*,
                                               uint32_t,
                                               const vr::DriverPose_t&,
                                               uint32_t );

constexpr double k_rad2deg = 180.0 / 3.14159265358979323846;

HANDLE s_shmHandle = nullptr;
stablest::AnkleLockIPC* s_ipc = nullptr;

TrackedDevicePoseUpdatedFn s_origTrackedDevicePoseUpdated = nullptr;
void** s_hookedVtableSlot = nullptr;
std::atomic<bool> s_hookInstalled{ false };

std::mutex s_stateMutex;
std::optional<stablest::AnkleLockIPC> s_lastIpcSnapshot;
const Clock::time_point s_epoch = Clock::now();
stablest::AnkleDriverCoordinator s_coordinator;

double nowSeconds()
{
    return std::chrono::duration<double>( Clock::now() - s_epoch ).count();
}

void openSharedMemory()
{
    if ( s_ipc != nullptr )
    {
        return;
    }
    s_shmHandle = CreateFileMappingW( INVALID_HANDLE_VALUE,
                                      nullptr,
                                      PAGE_READWRITE,
                                      0,
                                      static_cast<DWORD>( sizeof( stablest::AnkleLockIPC ) ),
                                      stablest::k_ankleIpcMappingName );
    if ( !s_shmHandle )
    {
        return;
    }
    const bool alreadyExisted = ( GetLastError() == ERROR_ALREADY_EXISTS );
    void* view = MapViewOfFile( s_shmHandle, FILE_MAP_ALL_ACCESS, 0, 0, sizeof( stablest::AnkleLockIPC ) );
    if ( !view )
    {
        CloseHandle( s_shmHandle );
        s_shmHandle = nullptr;
        return;
    }
    s_ipc = static_cast<stablest::AnkleLockIPC*>( view );
    if ( !alreadyExisted )
    {
        std::memset( s_ipc, 0, sizeof( stablest::AnkleLockIPC ) );
        s_ipc->magic = stablest::k_ankleIpcMagic;
        s_ipc->version = stablest::k_ankleIpcVersion;
        s_ipc->waistDeviceIndex = -1;
        s_ipc->leftFootDeviceIndex = -1;
        s_ipc->rightFootDeviceIndex = -1;
        s_ipc->upVecRaw[1] = 1.0f;
    }
    s_ipc->driverHookActive = s_hookInstalled.load() ? 1u : 0u;
}

void closeSharedMemory()
{
    if ( s_ipc )
    {
        s_ipc->driverHookActive = 0u;
        UnmapViewOfFile( s_ipc );
        s_ipc = nullptr;
    }
    if ( s_shmHandle )
    {
        CloseHandle( s_shmHandle );
        s_shmHandle = nullptr;
    }
}

bool readIpcSnapshot( stablest::AnkleLockIPC& out )
{
    if ( !s_ipc )
    {
        return false;
    }
    for ( int attempt = 0; attempt < 4; ++attempt )
    {
        const uint32_t seq1 = s_ipc->seq;
        MemoryBarrier();
        if ( ( seq1 & 1u ) != 0u )
        {
            continue;
        }
        if ( s_lastIpcSnapshot && seq1 == s_lastIpcSnapshot->seq )
        {
            return false;
        }
        std::memcpy( &out, s_ipc,
                     offsetof( stablest::AnkleLockIPC, driverHeartbeat ) );
        MemoryBarrier();
        const uint32_t seq2 = s_ipc->seq;
        if ( seq1 == seq2 )
        {
            return out.magic == stablest::k_ankleIpcMagic
                   && out.version == stablest::k_ankleIpcVersion;
        }
    }
    return false;
}

inline stablest::Quat toQuat( const vr::HmdQuaternion_t& q )
{
    return stablest::normalizeQuat( { q.w, q.x, q.y, q.z } );
}

std::optional<vr::DriverPose_t> stabilizePose( uint32_t deviceIndex,
                                              const vr::DriverPose_t& newPose )
{
    std::lock_guard<std::mutex> lock( s_stateMutex );
    stablest::AnkleLockIPC latest{};
    if ( readIpcSnapshot( latest ) )
    {
        s_lastIpcSnapshot = latest;
    }
    if ( !s_lastIpcSnapshot )
    {
        return std::nullopt;
    }

    // A concurrent overlay write must not interrupt a corrected pose stream.
    // The cached heartbeat still expires if the writer stops publishing.
    const auto& snap = *s_lastIpcSnapshot;
    const int32_t devIdx = static_cast<int32_t>( deviceIndex );
    const bool isWaist = ( snap.waistDeviceIndex >= 0 && devIdx == snap.waistDeviceIndex );
    const bool isLeft = ( snap.leftFootDeviceIndex >= 0 && devIdx == snap.leftFootDeviceIndex );
    const bool isRight = ( snap.rightFootDeviceIndex >= 0 && devIdx == snap.rightFootDeviceIndex );

    if ( !isWaist && !isLeft && !isRight )
    {
        return std::nullopt;
    }

    const double tNow = nowSeconds();
    const bool poseHealthy = newPose.poseIsValid
                             && newPose.deviceIsConnected
                             && newPose.result == vr::TrackingResult_Running_OK;
    s_coordinator.syncOverlayAndDevices( snap, tNow );

    if ( isWaist )
    {
        const stablest::Quat qWfd = toQuat( newPose.qWorldFromDriverRotation );
        const stablest::Quat qRot = toQuat( newPose.qRotation );
        const stablest::Quat qDfh = toQuat( newPose.qDriverFromHeadRotation );
        const stablest::Quat qWorld = stablest::multiplyQuat( qWfd, stablest::multiplyQuat( qRot, qDfh ) );
        const stablest::Vec3 upRaw
            = snap.hasFloorBasis
                  ? stablest::normalizeVec( { snap.upVecRaw[0], snap.upVecRaw[1], snap.upVecRaw[2] } )
                  : stablest::Vec3{ 0.0, 1.0, 0.0 };

        s_coordinator.onWaistPose( qWorld, upRaw, tNow, poseHealthy, newPose.poseTimeOffset );
        return std::nullopt;
    }

    if ( !poseHealthy )
    {
        s_coordinator.onFootInvalid( isLeft );
        if ( s_ipc )
        {
            if ( isLeft )
            {
                s_ipc->leftCorrectionDeg = 0.0f;
                s_ipc->leftState = static_cast<uint8_t>( stablest::FootFilterState::Normal );
                s_ipc->leftLifted = 0;
            }
            else
            {
                s_ipc->rightCorrectionDeg = 0.0f;
                s_ipc->rightState = static_cast<uint8_t>( stablest::FootFilterState::Normal );
                s_ipc->rightLifted = 0;
            }
        }
        return std::nullopt;
    }

    const stablest::Quat qWfd = toQuat( newPose.qWorldFromDriverRotation );
    const stablest::Quat qRot = toQuat( newPose.qRotation );
    const stablest::Quat qDfh = toQuat( newPose.qDriverFromHeadRotation );

    const stablest::Vec3 pDriver{
        newPose.vecPosition[0], newPose.vecPosition[1], newPose.vecPosition[2]
    };
    const stablest::Vec3 pRotW = stablest::rotateVec( qWfd, pDriver );
    const stablest::Vec3 pWorld{
        newPose.vecWorldFromDriverTranslation[0] + pRotW.x,
        newPose.vecWorldFromDriverTranslation[1] + pRotW.y,
        newPose.vecWorldFromDriverTranslation[2] + pRotW.z,
    };

    const stablest::Vec3 rawAngVel{
        newPose.vecAngularVelocity[0], newPose.vecAngularVelocity[1], newPose.vecAngularVelocity[2]
    };
    const stablest::Vec3 rawAngAcc{
        newPose.vecAngularAcceleration[0],
        newPose.vecAngularAcceleration[1],
        newPose.vecAngularAcceleration[2]
    };

    const auto footRes = s_coordinator.processFootPose(
        isLeft, snap, tNow, qWfd, qRot, qDfh, pWorld, rawAngVel, rawAngAcc,
        newPose.poseTimeOffset );
    if ( s_ipc )
    {
        if ( isLeft )
        {
            s_ipc->leftCorrectionDeg = static_cast<float>( footRes.correctionRad * k_rad2deg );
            s_ipc->leftState = static_cast<uint8_t>( footRes.state );
            s_ipc->leftLifted = footRes.lifted ? 1u : 0u;
        }
        else
        {
            s_ipc->rightCorrectionDeg = static_cast<float>( footRes.correctionRad * k_rad2deg );
            s_ipc->rightState = static_cast<uint8_t>( footRes.state );
            s_ipc->rightLifted = footRes.lifted ? 1u : 0u;
        }
    }

    if ( !footRes.modified )
    {
        return std::nullopt;
    }

    vr::DriverPose_t modifiedPose = newPose;
    modifiedPose.qRotation.w = footRes.outDriverRotation.w;
    modifiedPose.qRotation.x = footRes.outDriverRotation.x;
    modifiedPose.qRotation.y = footRes.outDriverRotation.y;
    modifiedPose.qRotation.z = footRes.outDriverRotation.z;

    modifiedPose.vecAngularVelocity[0] = footRes.outAngularVelocity.x;
    modifiedPose.vecAngularVelocity[1] = footRes.outAngularVelocity.y;
    modifiedPose.vecAngularVelocity[2] = footRes.outAngularVelocity.z;

    modifiedPose.vecAngularAcceleration[0] = footRes.outAngularAcceleration.x;
    modifiedPose.vecAngularAcceleration[1] = footRes.outAngularAcceleration.y;
    modifiedPose.vecAngularAcceleration[2] = footRes.outAngularAcceleration.z;

    return modifiedPose;
}

void HookedTrackedDevicePoseUpdated( vr::IVRServerDriverHost* pThis,
                                     uint32_t unWhichDevice,
                                     const vr::DriverPose_t& newPose,
                                     uint32_t unPoseStructSize )
{
    const auto orig = s_origTrackedDevicePoseUpdated;
    if ( !orig )
    {
        return;
    }
    const auto correctedPose = unPoseStructSize == sizeof( vr::DriverPose_t )
                                   ? stabilizePose( unWhichDevice, newPose )
                                   : std::nullopt;
    orig( pThis, unWhichDevice, correctedPose ? *correctedPose : newPose, unPoseStructSize );
}

class StableSTAnkleServerDriver final : public vr::IServerTrackedDeviceProvider
{
public:
    vr::EVRInitError Init( vr::IVRDriverContext* pDriverContext ) override
    {
        VR_INIT_SERVER_DRIVER_CONTEXT( pDriverContext );
        {
            std::lock_guard<std::mutex> lock( s_stateMutex );
            openSharedMemory();
            s_lastIpcSnapshot.reset();
            s_coordinator.reset();
        }

        vr::IVRServerDriverHost* host = vr::VRServerDriverHost();
        if ( host )
        {
            void** vtable = *reinterpret_cast<void***>( host );
            if ( vtable && vtable[1] )
            {
                DWORD oldProtect = 0;
                if ( VirtualProtect( &vtable[1], sizeof( void* ), PAGE_READWRITE, &oldProtect ) )
                {
                    s_origTrackedDevicePoseUpdated = reinterpret_cast<TrackedDevicePoseUpdatedFn>( vtable[1] );
                    vtable[1] = reinterpret_cast<void*>( &HookedTrackedDevicePoseUpdated );
                    s_hookedVtableSlot = &vtable[1];
                    VirtualProtect( &vtable[1], sizeof( void* ), oldProtect, &oldProtect );
                    s_hookInstalled.store( true );
                    {
                        std::lock_guard<std::mutex> lock( s_stateMutex );
                        if ( s_ipc )
                        {
                            s_ipc->driverHookActive = 1u;
                        }
                    }
                    if ( vr::VRDriverLog() )
                    {
                        vr::VRDriverLog()->Log( "[StableSTAnkle] Hooked IVRServerDriverHost::TrackedDevicePoseUpdated" );
                    }
                }
            }
        }
        return vr::VRInitError_None;
    }

    void Cleanup() override
    {
        if ( s_hookInstalled.exchange( false ) && s_hookedVtableSlot && s_origTrackedDevicePoseUpdated )
        {
            DWORD oldProtect = 0;
            if ( VirtualProtect( s_hookedVtableSlot, sizeof( void* ), PAGE_READWRITE, &oldProtect ) )
            {
                if ( *s_hookedVtableSlot == reinterpret_cast<void*>( &HookedTrackedDevicePoseUpdated ) )
                {
                    *s_hookedVtableSlot = reinterpret_cast<void*>( s_origTrackedDevicePoseUpdated );
                }
                VirtualProtect( s_hookedVtableSlot, sizeof( void* ), oldProtect, &oldProtect );
            }
            s_hookedVtableSlot = nullptr;
        }
        {
            std::lock_guard<std::mutex> lock( s_stateMutex );
            closeSharedMemory();
            s_lastIpcSnapshot.reset();
        }
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char* const* GetInterfaceVersions() override { return vr::k_InterfaceVersions; }

    void RunFrame() override
    {
        std::lock_guard<std::mutex> lock( s_stateMutex );
        if ( s_ipc )
        {
            s_ipc->driverHeartbeat = s_ipc->driverHeartbeat + 1u;
            s_ipc->driverHookActive = s_hookInstalled.load() ? 1u : 0u;
        }
    }

    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}
};

StableSTAnkleServerDriver s_serverDriver;

} // namespace

extern "C" __declspec( dllexport ) void* HmdDriverFactory( const char* pInterfaceName, int* pReturnCode )
{
    if ( pInterfaceName && std::strcmp( vr::IServerTrackedDeviceProvider_Version, pInterfaceName ) == 0 )
    {
        return &s_serverDriver;
    }
    if ( pReturnCode )
    {
        *pReturnCode = vr::VRInitError_Init_InterfaceNotFound;
    }
    return nullptr;
}
