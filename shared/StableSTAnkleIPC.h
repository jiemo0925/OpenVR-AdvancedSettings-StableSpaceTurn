#pragma once

#include <cstdint>

namespace stablest
{
constexpr uint32_t k_ankleIpcMagic = 0x5354414Bu; // 'STAK'
constexpr uint32_t k_ankleIpcVersion = 1u;
constexpr wchar_t k_ankleIpcMappingName[] = L"Local\\StableST_AnkleLock_IPC_v1";

enum class AnkleDriverMode : uint8_t
{
    SteamVR = 0,  // angular velocity in driver space
    OpenHouse = 1, // angular velocity in local IMU space
};

enum class AnkleFilterMode : uint8_t
{
    Off = 0,
    LiftGatedOnly = 1,   // Hard lock while turning, unlock on lift (or stop timeout)
    DampingOnly = 2,     // Relative-to-waist low-pass damping, smooth decay on release
    ComboDampedLift = 3, // Damping while turning + lift-gated unlock (recommended)
};

enum class AnkleFootPolicy : uint8_t
{
    SameSide = 0,     // Left space turn -> Left foot, Right space turn -> Right foot
    OppositeSide = 1, // Left space turn -> Right foot, Right space turn -> Left foot
    BothFeet = 2,     // Lock both feet on any horizontal turn
};

// Shared memory layout between AdvancedSettings.exe (writer) and driver_stablest_ankle.dll (reader/telemetry).
// Writer updates control fields using a seqlock on `seq` (odd = write in progress, even = stable).
// Driver updates telemetry fields using atomic writes on `driverHeartbeat` and debug diagnostics.
struct AnkleLockIPC
{
    uint32_t magic;
    uint32_t version;
    volatile uint32_t seq;          // Seqlock sequence counter written by overlay
    volatile uint32_t heartbeat;    // Incremented every overlay tick; 300ms stall -> decay

    // Tracked device indices resolved by overlay (-1 = unavailable/unassigned)
    int32_t waistDeviceIndex;
    int32_t leftFootDeviceIndex;
    int32_t rightFootDeviceIndex;

    // Active per-foot lock requests for current frame (0 = unlocked, 1 = active)
    uint8_t lockLeft;
    uint8_t lockRight;
    uint8_t filterMode;             // AnkleFilterMode
    uint8_t speedAdaptiveDamping;   // 0 = fixed tau, 1 = scale tau by turnAngularSpeed

    // Tuning parameters
    float turnAngularSpeedRad;      // Current absolute horizontal space turn speed (rad/s)
    float tauDampSeconds;           // Relative-to-waist damping time constant (s), e.g. 1.0
    float stopTimeoutSeconds;       // Fallback slow-release timeout if foot stays planted (s), e.g. 1.8
    float liftThresholdMeters;      // Height above local floor baseline to consider foot lifted (m), e.g. 0.06
    float maxCorrectionRad;         // Accumulated yaw limit in radians (10-180 deg, default 90)

    // Standing floor Up vector and offset expressed in SteamVR Raw tracking space:
    //   heightAboveStandingFloor = dot(upVecRaw, posRaw) + floorOffsetRaw
    float upVecRaw[3];
    float floorOffsetRaw;
    uint8_t hasFloorBasis;          // 1 if upVecRaw/floorOffsetRaw are valid
    AnkleDriverMode driverMode;     // First reserved byte in v1. Zero retains the original convention.
    uint8_t reserved[2];

    // Driver -> Overlay telemetry (written only by driver_stablest_ankle.dll)
    volatile uint32_t driverHeartbeat;
    volatile uint32_t driverHookActive;
    float leftCorrectionDeg;
    float rightCorrectionDeg;
    uint8_t leftState;              // 0=normal, 1=active, 2=pending_lift, 3=air_blend, 4=timeout_blend
    uint8_t rightState;
    uint8_t leftLifted;
    uint8_t rightLifted;
};

} // namespace stablest
