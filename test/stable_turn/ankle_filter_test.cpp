#include "../../shared/AnkleYawFilter.h"
#include "../../shared/StableSTAnkleIPC.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
constexpr double k_pi = 3.14159265358979323846;
constexpr double k_deg2rad = k_pi / 180.0;
constexpr double k_rad2deg = 180.0 / k_pi;

void check( bool cond, const char* msg )
{
    if ( !cond )
    {
        throw std::runtime_error( msg );
    }
}

void checkNear( double actual, double expected, double tol, const char* msg )
{
    if ( std::abs( actual - expected ) > tol )
    {
        std::cerr << msg << " (actual=" << actual << ", expected=" << expected << ")\n";
        throw std::runtime_error( msg );
    }
}

using namespace stablest;

AnkleLockIPC makeIpc( int32_t waistIdx,
                      int32_t leftIdx,
                      uint8_t filterMode,
                      bool lockLeft,
                      uint32_t heartbeat )
{
    AnkleLockIPC ipc{};
    ipc.magic = k_ankleIpcMagic;
    ipc.version = k_ankleIpcVersion;
    ipc.heartbeat = heartbeat;
    ipc.waistDeviceIndex = waistIdx;
    ipc.leftFootDeviceIndex = leftIdx;
    ipc.rightFootDeviceIndex = -1;
    ipc.lockLeft = lockLeft ? 1u : 0u;
    ipc.lockRight = 0u;
    ipc.filterMode = filterMode;
    ipc.speedAdaptiveDamping = 0u;
    ipc.tauDampSeconds = 1.0f;
    ipc.stopTimeoutSeconds = 1.8f;
    ipc.liftThresholdMeters = 0.06f;
    ipc.maxCorrectionRad = 1.134464f;
    ipc.upVecRaw[0] = 0.0f;
    ipc.upVecRaw[1] = 1.0f;
    ipc.upVecRaw[2] = 0.0f;
    ipc.floorOffsetRaw = 0.0f;
    ipc.hasFloorBasis = 1u;
    return ipc;
}

void testMountingOffsetInvariance()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat mountOffset = multiplyQuat(
        fromAxisAngle( { 0, 1, 0 }, 142.0 * k_deg2rad ),
        multiplyQuat( fromAxisAngle( { 1, 0, 0 }, 53.0 * k_deg2rad ),
                      fromAxisAngle( { 0, 0, 1 }, -37.0 * k_deg2rad ) ) );

    SingleFootYawStabilizer stab;
    FootFilterParams params;
    params.filterMode = static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly );
    params.liftThresholdMeters = 0.06;

    Quat foot0 = mountOffset;
    stab.update( foot0, 0.0, 0.0, 1.0 / 90.0, false, params, up );

    const Quat foot1 = multiplyQuat(
        fromAxisAngle( up, 25.0 * k_deg2rad ),
        multiplyQuat( fromAxisAngle( { 1, 0, 0 }, 20.0 * k_deg2rad ), mountOffset ) );

    const double corr = stab.update(
        foot1, 0.0, 10.0 * k_deg2rad, 1.0 / 90.0, true, params, up );
    checkNear( corr * k_rad2deg, -15.0, 0.3, "Hard lock must cancel relative yaw regardless of mount" );

    const Quat out1 = multiplyQuat( fromAxisAngle( up, corr ), foot1 );
    const double netYaw = deltaTwistAngle( foot0, out1, up );
    checkNear( netYaw * k_rad2deg, 10.0, 0.3, "Output foot world yaw must match waist +10 deg" );

    const Quat qExpected = multiplyQuat(
        fromAxisAngle( up, 10.0 * k_deg2rad ),
        multiplyQuat( fromAxisAngle( { 1, 0, 0 }, 20.0 * k_deg2rad ), mountOffset ) );
    const double dotQ = std::abs( out1.w * qExpected.w + out1.x * qExpected.x
                                  + out1.y * qExpected.y + out1.z * qExpected.z );
    check( dotQ > 0.9999, "Left-multiplication around up must preserve full 3D pitch/roll" );
}

void testComboDampingAndLiftGatedUnlock()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    SingleFootYawStabilizer stab;
    FootFilterParams params;
    params.filterMode = static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift );
    params.tauDampSeconds = 1.0;
    params.speedAdaptive = false;
    params.stopTimeoutSeconds = 1.8;
    params.liftThresholdMeters = 0.06;

    const double dt = 1.0 / 90.0;
    double footYawDeg = 0.0;

    for ( int i = 0; i < 10; ++i )
    {
        stab.update( fromAxisAngle( up, 0.0 ), 0.02, 0.0, dt, false, params, up );
    }

    for ( int i = 0; i < 180; ++i )
    {
        const double t = i * dt;
        footYawDeg = 60.0 * ( t / 2.0 ) + 20.0 * std::sin( t * 2.0 * k_pi * 2.0 );
        stab.update( fromAxisAngle( up, footYawDeg * k_deg2rad ), 0.02, 0.0, dt, true, params, up );
    }

    const double residualAtRelease = std::abs( stab.correctionRad() * k_rad2deg );
    check( residualAtRelease > 12.0 && residualAtRelease < 46.0,
           "Combo damping must reduce 60 deg drift significantly before release" );

    const double visualYawAtRelease = footYawDeg * k_deg2rad + stab.correctionRad();
    for ( int i = 0; i < 30; ++i )
    {
        stab.update( fromAxisAngle( up, 60.0 * k_deg2rad ), 0.02, 0.0, dt, false, params, up );
    }
    check( stab.state() == FootFilterState::PendingLift, "Planted foot must wait in PendingLift" );
    checkNear( 60.0 * k_deg2rad + stab.correctionRad(),
               visualYawAtRelease,
               1e-4,
               "Planted visual foot yaw must not skid while pending" );

    for ( int i = 0; i < 25; ++i )
    {
        stab.update( fromAxisAngle( up, 60.0 * k_deg2rad ), 0.12, 0.0, dt, false, params, up );
    }
    check( stab.state() == FootFilterState::Normal, "Lifted foot must complete AirBlend to Normal" );
    checkNear( stab.correctionRad(), 0.0, 1e-4, "Correction must reach 0 after AirBlend" );
}

void testExtremeStopTimeoutFallback()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    SingleFootYawStabilizer stab;
    FootFilterParams params;
    params.filterMode = static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly );
    params.stopTimeoutSeconds = 1.0;
    params.liftThresholdMeters = 0.06;

    const double dt = 1.0 / 90.0;
    stab.update( fromAxisAngle( up, 0.0 ), 0.0, 0.0, dt, false, params, up );
    stab.update( fromAxisAngle( up, 50.0 * k_deg2rad ), 0.0, 0.0, dt, true, params, up );

    for ( int i = 0; i < 95; ++i )
    {
        stab.update( fromAxisAngle( up, 50.0 * k_deg2rad ), 0.0, 0.0, dt, false, params, up );
    }
    check( stab.state() == FootFilterState::TimeoutBlend, "Must enter TimeoutBlend after stop timeout" );

    for ( int i = 0; i < 200; ++i )
    {
        stab.update( fromAxisAngle( up, 50.0 * k_deg2rad ), 0.0, 0.0, dt, false, params, up );
    }
    check( stab.state() == FootFilterState::Normal, "TimeoutBlend must recover to Normal" );
    checkNear( stab.correctionRad(), 0.0, 1e-4, "Correction must be 0 after TimeoutBlend" );
}

void testHorizontalSpaceTurnDetector()
{
    HorizontalSpaceTurnDetector det;
    const double dt = 1.0 / 90.0;
    const double minSpeed = 12.0 * k_deg2rad;

    det.update( fromAxisAngle( { 0, 1, 0 }, 0.0 ), dt, false, minSpeed );

    auto out = det.update( fromAxisAngle( { 0, 1, 0 }, 60.0 * dt * k_deg2rad ), dt, false, minSpeed );
    check( out.direction == 1, "Pure right horizontal yaw must detect +1" );

    out = det.update( fromAxisAngle( { 0, 1, 0 }, 0.0 ), dt, false, minSpeed );
    check( out.direction == -1, "Pure left horizontal yaw must detect -1" );

    const Quat mixed = multiplyQuat(
        fromAxisAngle( { 0, 1, 0 }, 40.0 * dt * k_deg2rad ),
        fromAxisAngle( { 1, 0, 0 }, 15.0 * dt * k_deg2rad ) );
    out = det.update( mixed, dt, false, minSpeed );
    check( out.direction == 0, "Pitch/roll mixed rotation must NOT trigger pure-horizontal auto-detect" );

    det.reset();
    det.update( fromAxisAngle( { 0, 1, 0 }, 0.0 ), dt, true, minSpeed );
    out = det.update( fromAxisAngle( { 0, 1, 0 }, 60.0 * dt * k_deg2rad ), dt, true, minSpeed );
    check( out.direction == 0, "Static playspace tilt must suppress pure-horizontal auto-detect" );

    det.reset();
    det.update( fromAxisAngle( { 0, 1, 0 }, 0.0 ), dt, false, minSpeed );
    out = det.update( fromAxisAngle( { 0, 1, 0 }, 90.0 * k_deg2rad ), dt, false, minSpeed );
    check( out.direction == 0, "Single-frame teleport must be rejected" );
}

// P2-1: Missing waist, waist tracking lost, disconnect, reconnect, and device index change
void testWaistLivenessDisconnectAndReconnect()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{ 1.0, 0.0, 0.0, 0.0 };
    const double dt = 1.0 / 90.0;
    double t = 0.0;
    uint32_t hb = 1;

    // Case A: No waist device assigned (waistIdx == -1) -> MUST NOT lock foot!
    {
        AnkleDriverCoordinator coord;
        auto ipc = makeIpc( -1, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, 0.0 ), id, {}, {}, {} );
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        auto res = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 20.0 * k_deg2rad ), id, {}, {}, {} );
        check( !res.modified, "Without waist tracker, foot must NOT be locked" );
        checkNear( res.correctionRad, 0.0, 1e-6, "Without waist tracker, correction must remain 0" );
    }

    // Case B: Valid waist locks foot, then waist loses tracking -> must smoothly decay to 0 and rebuild on reconnect without jump
    {
        AnkleDriverCoordinator coord;
        t = 0.0;
        hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( fromAxisAngle( up, 0.0 ), up, t, true );
        coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, 0.0 ), id, {}, {}, {} );

        // Foot turns +20 deg while waist stays at 0 -> locked at -20 deg
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( fromAxisAngle( up, 0.0 ), up, t, true );
        auto lockedRes = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 20.0 * k_deg2rad ), id, {}, {}, {} );
        checkNear( lockedRes.correctionRad * k_rad2deg, -20.0, 0.3, "Active valid waist must lock foot" );

        // Waist loses tracking -> correction must decay smoothly toward 0 (no snap, no staying stuck locked)
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( fromAxisAngle( up, 0.0 ), up, t, false );
        double prevAbs = std::abs( lockedRes.correctionRad );
        for ( int i = 0; i < 60; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            auto r = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 20.0 * k_deg2rad ), id, {}, {}, {} );
            check( std::abs( r.correctionRad ) <= prevAbs + 1e-6,
                   "Correction must decay monotonically when waist is lost" );
            prevAbs = std::abs( r.correctionRad );
        }
        check( prevAbs < 0.01, "Correction must decay cleanly to near zero when waist is lost" );

        // Waist reconnects at a totally different heading (+90 deg) -> first frame must rebuild reference with ZERO jump!
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( fromAxisAngle( up, 90.0 * k_deg2rad ), up, t, true );
        auto reconRes = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 20.0 * k_deg2rad ), id, {}, {}, {} );
        check( std::abs( reconRes.correctionRad * k_rad2deg ) < 1.0,
               "Waist reconnect at new angle must rebuild reference without a jump" );

        // Next frame: waist turns +5 deg (90 -> 95), foot turns +15 deg (20 -> 35) -> lock cancels +10 deg cleanly
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( fromAxisAngle( up, 95.0 * k_deg2rad ), up, t, true );
        auto afterRecon = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        checkNear( afterRecon.correctionRad * k_rad2deg, -10.0, 0.5,
                   "After reconnect, waist delta must resume tracking accurately" );

        // Waist replaced by different device index (3 -> 5) -> resets waist reference until new device submits pose
        t += dt;
        ipc.waistDeviceIndex = 5;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        check( !coord.isWaistAlive( 5, t ), "Swapped waist device must not be alive before first pose" );
    }
}

// P2-2: Exact consistency between continuous corrected pose rate and submitted prediction angular velocity
void testPredictionAngularVelocityConsistency()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{ 1.0, 0.0, 0.0, 0.0 };
    const double dt = 1.0 / 90.0;
    const double footYawRateRad = 30.0 * k_deg2rad;
    const double pitchRateRad = 18.0 * k_deg2rad;
    const double rollRateRad = -12.0 * k_deg2rad;

    // 1. Combo damping mode: waist still, foot turning steadily at +30 deg/s for 5s -> steady-state rate ~+30 deg/s
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift ), true, hb );
        ipc.tauDampSeconds = 1.0f;

        Quat prevOut = id;
        bool hasPrevOut = false;
        double lastPoseRateDeg = 0.0;
        double lastPredYawDeg = 0.0;

        for ( int i = 0; i < 450; ++i )
        {
            t = i * dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );

            const Quat qFoot = fromAxisAngle( up, footYawRateRad * t );
            const Vec3 rawAv{ pitchRateRad, footYawRateRad, rollRateRad };
            const Vec3 rawAa{ 1.5, 2.0, -1.0 };
            auto res = coord.processFootPose( true, ipc, t, id, qFoot, id, {}, rawAv, rawAa );

            if ( hasPrevOut )
            {
                const double poseRateDeg = ( deltaTwistAngle( prevOut, res.outDriverRotation, up ) / dt ) * k_rad2deg;
                const double predYawDeg = res.outAngularVelocity.y * k_rad2deg;
                checkNear( predYawDeg, poseRateDeg, 0.6,
                           "Predicted yaw velocity must match continuous corrected pose rate in damping mode" );
                // Pitch & roll angular velocity must be 100% preserved
                checkNear( res.outAngularVelocity.x, pitchRateRad, 1e-6, "Pitch angular velocity must be preserved" );
                checkNear( res.outAngularVelocity.z, rollRateRad, 1e-6, "Roll angular velocity must be preserved" );
                lastPoseRateDeg = poseRateDeg;
                lastPredYawDeg = predYawDeg;
            }
            prevOut = res.outDriverRotation;
            hasPrevOut = true;
        }
        // In steady state with tau=1.0s over 5s, damped rate approaches +30 deg/s (~29.8 deg/s)
        check( lastPoseRateDeg > 29.0 && lastPredYawDeg > 29.0,
               "Steady-state damped prediction yaw velocity must track ~30 deg/s, NOT 0 deg/s" );
    }

    // 2. Hard lock mode (LiftGatedOnly): waist turning +10 deg/s, foot turning +30 deg/s -> predicted yaw == +10 deg/s
    {
        AnkleDriverCoordinator coord;
        const double waistRateRad = 10.0 * k_deg2rad;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );

        for ( int i = 0; i < 30; ++i )
        {
            t = i * dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( fromAxisAngle( up, waistRateRad * t ), up, t, true );
            const Quat qFoot = fromAxisAngle( up, footYawRateRad * t );
            const Vec3 rawAv{ pitchRateRad, footYawRateRad, rollRateRad };
            auto res = coord.processFootPose( true, ipc, t, id, qFoot, id, {}, rawAv, {} );
            if ( i >= 2 )
            {
                checkNear( res.outAngularVelocity.y * k_rad2deg, 10.0, 0.5,
                           "Hard lock predicted yaw velocity must equal waist velocity (+10 deg/s)" );
                checkNear( res.outAngularVelocity.x, pitchRateRad, 1e-6, "Hard lock must preserve pitch velocity" );
                checkNear( res.outAngularVelocity.z, rollRateRad, 1e-6, "Hard lock must preserve roll velocity" );
            }
        }
    }
}

// P2-3: SpaceTurnLatch with comfortFactor == 0 and > 0, brief pauses, tracking loss, and release
void testSpaceTurnLatchWithComfortSkip()
{
    const double dt = 1.0 / 90.0;

    // Comfort factor = 3 -> skips 3*3 = 9 frames between updateHandTurn() samples (samples every 10th frame)
    {
        SpaceTurnLatch latch;
        const unsigned skipFrames = 9;
        for ( int frame = 0; frame < 60; ++frame )
        {
            const bool sampled = ( frame % 10 == 0 );
            // Continuous 45 deg/s right turn accumulated across 10 frames
            const double delta = sampled ? ( 45.0 * k_deg2rad * ( 10.0 * dt ) ) : 0.0;
            latch.update( true, false, sampled, delta, dt, skipFrames );
            check( latch.direction() == 1,
                   "Comfort frame skips must NOT drop SpaceTurnLatch direction during continuous turn" );
            checkNear( latch.speedRad() * k_rad2deg, 45.0, 5.0,
                       "Sampled speed across comfort-skipped frames must reflect true deg/s" );
        }

        // Release hand -> clears immediately on very next frame
        latch.update( false, false, false, 0.0, dt, skipFrames );
        check( latch.direction() == 0, "Releasing SpaceTurn hand must clear latch immediately" );
    }

    // Tracking loss while hand still held -> clears immediately
    {
        SpaceTurnLatch latch;
        latch.update( true, false, true, -30.0 * k_deg2rad * dt, dt, 0 );
        check( latch.direction() == -1, "Left turn must latch -1" );
        latch.update( true, true, false, 0.0, dt, 0 );
        check( latch.direction() == 0, "Tracking loss must clear SpaceTurnLatch immediately" );
    }

        // Brief pause (~50ms) with comfortFactor == 0 keeps latch; longer pause (~150ms) cleanly expires
    {
        SpaceTurnLatch latch;
        latch.update( true, false, true, 50.0 * k_deg2rad * dt, dt, 0 );
        for ( int i = 0; i < 4; ++i )
        {
            latch.update( true, false, true, 0.0, dt, 0 );
        }
        check( latch.direction() == 1, "Short 44ms pause while holding hand must preserve latch" );
        for ( int i = 0; i < 15; ++i )
        {
            latch.update( true, false, true, 0.0, dt, 0 );
        }
        check( latch.direction() == 0, "Extended pause with zero hand movement must expire latch" );
    }

    // Reviewer repro (P2-4): comfortSkipFrames=9, trigger frame dt=9ms, next 9 skipped frames dt=22ms each
    {
        SpaceTurnLatch latch;
        const unsigned skipFrames = 9;
        // Trigger frame at 9ms
        latch.update( true, false, true, 45.0 * k_deg2rad * 0.09, 0.009, skipFrames );
        check( latch.direction() == 1, "Initial 9ms sample must establish right turn" );
        // All 9 scheduled skipped frames run slowly at 22ms each (198ms total > old 139ms timer!)
        for ( int s = 1; s <= 9; ++s )
        {
            latch.update( true, false, false, 0.0, 0.022, skipFrames );
            check( latch.direction() == 1,
                   "Slow 22ms scheduled comfort-skip frames must NOT drop latch prematurely" );
        }
        // 10th frame delivers next valid sample (covering 9*22ms + 22ms = 220ms)
        latch.update( true, false, true, 45.0 * k_deg2rad * 0.220, 0.022, skipFrames );
        check( latch.direction() == 1, "Latch must remain active on arrival of next valid sample" );
        checkNear( latch.speedRad() * k_rad2deg, 45.0, 3.0, "Speed over stretched interval must match 45 deg/s" );

        // Genuine stop turning (sampled frames with 0 delta) must expire cleanly
        latch.update( true, false, true, 0.0, 0.022, skipFrames );
        for ( int s = 1; s <= 9; ++s )
        {
            latch.update( true, false, false, 0.0, 0.022, skipFrames );
        }
        latch.update( true, false, true, 0.0, 0.022, skipFrames );
        check( latch.direction() == 0, "Genuine stop turning on sampled frames must clear latch" );

        // Releasing hand mid-skip clears immediately
        latch.update( true, false, true, -40.0 * k_deg2rad * 0.09, 0.009, skipFrames );
        check( latch.direction() == -1, "Left turn must latch -1" );
        latch.update( false, false, false, 0.0, 0.022, skipFrames );
        check( latch.direction() == 0, "Hand release mid-skip must clear latch immediately" );
    }
}

// P2-2: Foot tracking loss (explicit invalid + 0.33s silent outage) must rebuild reference without spike
void testFootLossAndTimeoutRecovery()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{ 1.0, 0.0, 0.0, 0.0 };
    const double dt = 1.0 / 90.0;

    // Case A: Reviewer exact repro - 0.33s outage with +60 deg foot turn on same device index
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );

        // Establish steady tracking for 5 frames
        for ( int i = 0; i < 5; ++i )
        {
            t = i * dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );
        }

        // Foot has NO valid samples for 0.33s while waist & overlay heartbeat stay healthy
        for ( int i = 0; i < 30; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
        }

        // First recovered foot pose arrives at +60 deg yaw -> MUST NOT produce -60 deg jump or -600 deg/s spike!
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto rec = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 60.0 * k_deg2rad ), id, {}, { 0.0, 0.0, 0.0 }, {} );
        check( !rec.modified, "First sample after 0.33s foot outage must cleanly re-seed without modification" );
        checkNear( rec.correctionRad * k_rad2deg, 0.0, 1e-4, "Recovered foot correction must be 0 deg" );
        checkNear( rec.outAngularVelocity.y * k_rad2deg, 0.0, 1e-4, "Recovered foot predicted velocity must be 0 deg/s" );

        // Next valid frame: foot turns +5 deg (60 -> 65) while waist stays at 0 -> lock cancels only +5 deg!
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto next = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 65.0 * k_deg2rad ), id, {}, { 0.0, 5.0 * k_deg2rad / dt, 0.0 }, {} );
        checkNear( next.correctionRad * k_rad2deg, -5.0, 0.2,
                   "After recovery re-seed, lock must cancel only incremental motion (+5 deg)" );
    }

    // Case B: Explicit invalid foot notification (short outage < 0.1s) must also re-seed cleanly
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );

        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.onFootInvalid( true );

        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto rec = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 45.0 * k_deg2rad ), id, {}, {}, {} );
        check( !rec.modified, "First sample after explicit onFootInvalid must re-seed cleanly" );
        checkNear( rec.correctionRad, 0.0, 1e-6, "Correction after explicit invalid recovery must be 0" );
    }
}

// P2-3: Async waist/foot sampling (45/90 Hz, non-integer 60/90 & 72/90 Hz, jitter) must not oscillate
void testAsyncWaistFootSampling()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{ 1.0, 0.0, 0.0, 0.0 };
    const double rateRad = 30.0 * k_deg2rad;

    auto runAsyncScenario = [&]( double waistHz, double footHz, bool addJitter, const char* label ) {
        AnkleDriverCoordinator coord;
        const double dtW = 1.0 / waistHz;
        const double dtF = 1.0 / footHz;
        double nextW = 0.0;
        double nextF = 0.0;
        uint32_t hb = 1;
        int wCount = 0;
        int fCount = 0;

        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );

        Quat prevOut = id;
        double prevFootT = 0.0;
        bool hasPrevOut = false;

        for ( int step = 0; step < 300; ++step )
        {
            const bool doWaist = ( nextW <= nextF + 1e-9 );
            const double t = doWaist ? nextW : nextF;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );

            if ( doWaist )
            {
                coord.onWaistPose( fromAxisAngle( up, rateRad * t ), up, t, true );
                ++wCount;
                const double jitter = addJitter ? ( ( ( wCount % 3 ) - 1 ) * 0.002 ) : 0.0;
                nextW = wCount * dtW + jitter;
            }
            else
            {
                const Quat qFoot = fromAxisAngle( up, rateRad * t );
                const Vec3 rawAv{ 0.0, rateRad, 0.0 };
                auto res = coord.processFootPose( true, ipc, t, id, qFoot, id, {}, rawAv, {} );
                ++fCount;

                // After initial 4 waist samples warmup, output pose rate & predicted yaw vel must stay rock-steady at 30 deg/s!
                if ( wCount >= 4 && hasPrevOut )
                {
                    const double dtActual = t - prevFootT;
                    const double poseRateDeg
                        = ( deltaTwistAngle( prevOut, res.outDriverRotation, up ) / dtActual ) * k_rad2deg;
                    const double predYawDeg = res.outAngularVelocity.y * k_rad2deg;
                    checkNear( predYawDeg, 30.0, addJitter ? 2.0 : 0.5, label );
                    checkNear( poseRateDeg, 30.0, addJitter ? 2.0 : 0.5, label );
                }
                prevOut = res.outDriverRotation;
                prevFootT = t;
                hasPrevOut = true;

                const double jitter = addJitter ? ( ( ( fCount % 5 ) - 2 ) * 0.001 ) : 0.0;
                nextF = fCount * dtF + jitter;
            }
        }
    };

    runAsyncScenario( 45.0, 90.0, false, "45Hz waist / 90Hz foot must not oscillate (no 60/0/60/0)" );
    runAsyncScenario( 60.0, 90.0, false, "60Hz waist / 90Hz foot non-integer ratio must stay smooth" );
    runAsyncScenario( 72.0, 90.0, false, "72Hz waist / 90Hz foot non-integer ratio must stay smooth" );
    runAsyncScenario( 45.0, 90.0, true, "Jittered 45Hz waist / 90Hz foot must stay smooth" );
}

} // namespace

int main()
{
    testMountingOffsetInvariance();
    testComboDampingAndLiftGatedUnlock();
    testExtremeStopTimeoutFallback();
    testHorizontalSpaceTurnDetector();
    testWaistLivenessDisconnectAndReconnect();
    testPredictionAngularVelocityConsistency();
    testSpaceTurnLatchWithComfortSkip();
    testFootLossAndTimeoutRecovery();
    testAsyncWaistFootSampling();
    std::cout << "ALL ANKLE FILTER & COORDINATOR TESTS PASSED!\n";
    return 0;
}
