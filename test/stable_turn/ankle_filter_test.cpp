#include "../../shared/AnkleYawFilter.h"
#include "../../shared/StableSTAnkleIPC.h"

#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
constexpr double k_pi = 3.14159265358979323846;
constexpr double k_deg2rad = k_pi / 180.0;
constexpr double k_rad2deg = 180.0 / k_pi;

void check( bool cond, const char* msg )
{
    if ( !cond )
    {
        std::cerr << msg << "\n";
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
    ipc.maxCorrectionRad = static_cast<float>( k_defaultCorrectionLimitRad );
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

void testPivotAndFootReturn()
{
    const Vec3 up{ 0, 1, 0 };
    // Both feet, all modes, a fast and a slow return, including a crossing
    // between samples. The visible gap may be smaller than the physical 90 deg.
    for ( int sign : { -1, 1 } )
    for ( int mode : { 1, 2, 3 } )
    for ( int steps : { 9, 72 } )
    for ( int path : { 0, 1, 2, 3 } ) // held, planted, lifted, lifted after release
    {
        SingleFootYawStabilizer stab;
        FootFilterParams p;
        p.filterMode = static_cast<uint8_t>( mode );
        p.maxCorrectionRad = 65 * k_deg2rad; // Previous fixed limit remains selectable.
        p.speedAdaptive = false;
        auto step = [&]( double foot, double waistDelta, bool locked, bool lifted ) {
            const auto q = fromAxisAngle( up, sign * foot * k_deg2rad );
            return sign * k_rad2deg * stab.update( q, lifted ? 0.12 : 0.0, sign * waistDelta * k_deg2rad,
                                                   1.0 / 90.0, locked, p, up );
        };
        step( 0, 0, false, false );
        double gap = 0;
        for ( int i = 0; i < 90; ++i ) gap = step( 0, 1, true, false );
        check( gap > 50 && gap <= 65.001, "Pivot must retain damping and correction cap" );
        for ( int i = 1; i <= steps; ++i )
        {
            const double actual = i * 90.0 / steps;
            const double corr = step( actual, 0, path == 0, path == 2 || ( path == 3 && i > 2 ) );
            checkNear( actual + corr, std::max( gap, actual ), 1e-7,
                       "Returning foot must consume gap before moving virtual foot" );
        }
        checkNear( step( 90, 0, false, false ), 0, 1e-8, "No offset after return" );
        check( stab.state() == FootFilterState::Normal, "Release after return must not relock" );
    }
}

void testCorrectionLimit()
{
    const Vec3 up{ 0, 1, 0 };
    checkNear( FootFilterParams{}.maxCorrectionRad, 90 * k_deg2rad, 1e-9, "Default correction limit" );
    for ( int sign : { -1, 1 } )
    for ( auto driver : { AnkleDriverMode::SteamVR, AnkleDriverMode::OpenHouse } )
    for ( double limit : { 0.0, 1.0, 10.0, 65.0, 90.0, 137.0, 180.0, 200.0,
                           std::numeric_limits<double>::quiet_NaN() } )
    {
        AnkleDriverCoordinator coord;
        auto ipc = makeIpc( 3, 4, 1, true, 1 );
        ipc.driverMode = driver;
        ipc.maxCorrectionRad = static_cast<float>( limit * k_deg2rad );
        const double expected = limit > 0 ? std::clamp( limit, 10.0, 180.0 ) : 90.0;
        for ( int i = 0; i <= 360; ++i )
        {
            const double t = i * 0.01;
            ++ipc.heartbeat;
            coord.syncOverlayAndDevices( ipc, t );
            const double waist = std::min( i, 180 );
            const double foot = std::max( 0, i - 180 );
            coord.onWaistPose( fromAxisAngle( up, sign * waist * k_deg2rad ), up, t, true );
            const auto result = coord.processFootPose(
                true, ipc, t, {}, fromAxisAngle( up, sign * foot * k_deg2rad ), {}, {}, {}, {} );
            const double target = std::max( 0.0, std::min( waist, expected ) - foot );
            check( std::isfinite( result.correctionRad ), "Limit must be finite" );
            checkNear( sign * result.correctionRad * k_rad2deg, target, 1e-4,
                       "IPC limit must apply in both directions and allow return from 180 degrees" );
        }
    }

    SingleFootYawStabilizer stab;
    FootFilterParams p;
    p.filterMode = 1;
    p.maxCorrectionRad = k_pi;
    auto step = [&]( double delta ) {
        return stab.update( {}, 0, delta * k_deg2rad, 0.01, true, p, up ) * k_rad2deg;
    };
    step( 0 );
    for ( int i = 0; i < 150; ++i ) step( 1 );
    p.maxCorrectionRad = 90 * k_deg2rad;
    checkNear( step( 0 ), 149.1, 1e-6, "Lowering the cap must not snap a planted foot" );
    for ( int i = 0; i < 70; ++i ) step( 0 );
    checkNear( step( 0 ), 90, 1e-6, "Lower cap must take effect during active lock" );
    p.maxCorrectionRad = k_pi;
    checkNear( step( 0 ), 90, 1e-6, "Raising the cap must not restore discarded yaw" );
    checkNear( step( 5 ), 95, 1e-6, "New yaw motion can use the higher limit" );
}

void testPartialReturnAndTimeout()
{
    const Vec3 up{ 0, 1, 0 };
    for ( bool lifted : { false, true } )
    {
        SingleFootYawStabilizer stab;
        FootFilterParams p;
        p.filterMode = 1;
        p.stopTimeoutSeconds = 0.3;
        auto step = [&]( double foot, double waistDelta, bool locked ) {
            return k_rad2deg * stab.update( fromAxisAngle( up, foot * k_deg2rad ),
                lifted && !locked ? 0.12 : 0.0, waistDelta * k_deg2rad, 0.01, locked, p, up );
        };
        step( 0, 0, true );
        step( 0, 45, true );
        double gap = 0;
        for ( int i = 0; i < ( lifted ? 4 : 35 ); ++i ) gap = step( 0, 0, false );
        check( stab.isBlending() && gap > 30 && gap < 45, "Start midway through release" );
        // 12 deg of absolute foot motion includes 2 deg of waist rotation.
        double residual = step( 12, 2, false );
        checkNear( residual, gap - 10, 1e-7, "Consume only the waist-relative return" );
        for ( int i = 1; i <= 120; ++i )
        {
            const double corr = step( 12 + i * 0.002, 0, false );
            check( corr >= 0 && corr <= residual, "Partial return must never spring back" );
            residual = corr;
        }
        check( stab.state() == FootFilterState::Normal, "Small tracker drift must not stall release" );
    }
}

void testReturnPrediction()
{
    const Vec3 up{ 0, 1, 0 };
    const Quat mount = fromAxisAngle( { 1, 0, 0 }, 1.1 );
    for ( auto driver : { AnkleDriverMode::SteamVR, AnkleDriverMode::OpenHouse } )
    {
        AnkleDriverCoordinator coord;
        auto ipc = makeIpc( 3, 4, 3, true, 1 );
        ipc.driverMode = driver;
        for ( int i = 0; i <= 35; ++i )
        {
            const double t = i * 0.01;
            const bool pivot = i <= 30;
            ipc.lockLeft = pivot;
            ++ipc.heartbeat;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( fromAxisAngle( up, std::min( i, 30 ) * k_deg2rad ), up, t, true );
            const Quat pose = multiplyQuat( fromAxisAngle( up, std::max( 0, i - 30 ) * 3 * k_deg2rad ), mount );
            const Quat frame = driver == AnkleDriverMode::OpenHouse ? pose : Quat{};
            const auto v = rotateVec( conjugateQuat( frame ), { 1, 5, 2 } );
            const auto a = rotateVec( conjugateQuat( frame ), { 3, 10, 4 } );
            const auto r = coord.processFootPose( true, ipc, t, {}, pose, {},
                                                   { 0, pivot ? 0.0 : 0.12, 0 }, v, a );
            if ( pivot ) continue;
            const auto velocity = rotateVec( frame, r.outAngularVelocity );
            checkNear( velocity.y, 0, 1e-6, "No prediction yaw while catching up" );
            checkNear( rotateVec( frame, r.outAngularAcceleration ).y, 0, 1e-6, "No return yaw acceleration" );
            checkNear( velocity.x, 1, 1e-6, "Keep pitch during return" );
            checkNear( velocity.z, 2, 1e-6, "Keep roll during return" );
        }
    }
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

    // Both the shorter silent gap and the original 0.33 s repro must re-seed.
    for ( const int missedFrames : { 12, 30 } )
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

        // Foot samples stop while waist and overlay heartbeat stay healthy.
        for ( int i = 0; i < missedFrames; ++i )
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
        check( !rec.modified, "First sample after a foot outage must pass through without a stale correction" );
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

void testWaistSampleGapDoesNotCatchUp()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;
    const double rate = 30.0 * k_deg2rad;
    AnkleDriverCoordinator coord;
    for ( int i = 0; i <= 112; ++i )
    {
        const double t = i * dt;
        const auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ),
                                  true, static_cast<uint32_t>( i + 1 ) );
        coord.syncOverlayAndDevices( ipc, t );
        const auto rotation = fromAxisAngle( up, rate * t );
        if ( ( i <= 90 && i % 2 == 0 ) || i >= 99 )
        {
            coord.onWaistPose( rotation, up, t, true );
        }
        const auto res = coord.processFootPose(
            true, ipc, t, id, rotation, id, {}, { 0.0, rate, 0.0 }, {} );
        if ( i >= 90 )
        {
            checkNear( res.outAngularVelocity.y * k_rad2deg, 30.0, 1.0,
                       "An expired waist reference must not stop or catch up on the next foot pose" );
            checkNear( res.correctionRad, 0.0, 0.01,
                       "Waist recovery must not inject a correction from the missing interval" );
        }
    }
}

void testLockedPredictionRejectsRawYawRateSpike()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;
    AnkleDriverCoordinator coord;
    for ( int i = 0; i < 12; ++i )
    {
        const double t = i * dt;
        const auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift ),
                                  true, static_cast<uint32_t>( i + 1 ) );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        const Vec3 rawVelocity{ 0.1, ( i % 2 == 0 ? -450.0 : 450.0 ) * k_deg2rad, -0.2 };
        const auto res = coord.processFootPose( true, ipc, t, id, id, id, {}, rawVelocity, {} );
        if ( i > 0 )
        {
            checkNear( res.outAngularVelocity.y, 0.0, 1e-6,
                       "A locked foot with no yaw motion must not reintroduce noisy raw yaw velocity" );
            checkNear( res.outAngularVelocity.x, rawVelocity.x, 1e-6, "Preserve pitch velocity" );
            checkNear( res.outAngularVelocity.z, rawVelocity.z, 1e-6, "Preserve roll velocity" );
        }
    }
}

void testWaistGapAndRecoveryWithNonZeroCorrectionDoesNotSnap()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;

    // Subcase A: PendingLift carrying -35 deg correction + 89ms waist RF gap (< 0.25s) -> zero snap, holds cleanly
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );

        // Build -35 deg correction over 10 frames
        double footYaw = 0.0;
        for ( int i = 1; i <= 10; ++i )
        {
            t = i * dt;
            footYaw = 3.5 * i * k_deg2rad;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, footYaw ), id, {}, {}, {} );
        }

        // Release lock -> enters PendingLift holding -35 deg
        ipc.lockLeft = 0;
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto prevRes = coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, footYaw ), id, {}, {}, {} );
        check( prevRes.state == FootFilterState::PendingLift, "Should enter PendingLift on release while planted" );
        checkNear( prevRes.correctionRad * k_rad2deg, -35.0, 0.5, "PendingLift should hold -35 deg" );

        // Waist drops packets for 8 frames (89ms: crosses 60ms extrap horizon, stays under 250ms stale timeout), then recovers
        for ( int i = 0; i < 12; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            if ( i >= 8 )
            {
                coord.onWaistPose( id, up, t, true );
            }
            auto r = coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, footYaw ), id, {}, {}, {} );
            const double stepDeg = std::abs( r.correctionRad - prevRes.correctionRad ) * k_rad2deg;
            check( stepDeg < 1.5, "Brief 89ms waist gap in PendingLift must NOT twitch or snap to 0" );
            check( std::abs( r.outAngularVelocity.y * k_rad2deg ) < 60.0,
                   "Brief 89ms waist gap in PendingLift must NOT inject angular velocity spike" );
            checkNear( r.correctionRad * k_rad2deg, -35.0, 1.0,
                       "PendingLift must preserve -35 deg across brief waist RF dropout and recovery" );
            prevRes = r;
        }
    }

    // Subcase B: Full waist disconnect (filterMode==0 decay for 3 frames) then waist reconnects while !lockReq ->
    // MUST smoothly blend residual correction to 0 instead of 1-frame teleporting from -26 deg to 0!
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );

        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto locked = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        check( locked.correctionRad * k_rad2deg < -30.0, "Locked foot should accumulate > 30 deg correction" );

        // Explicit waist disconnect + lock release
        ipc.lockLeft = 0;
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, false );
        auto prevRes = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );

        // Duplicate timestamp during filterMode==0 must NOT snap correction to 0
        auto dupRes = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        checkNear( dupRes.correctionRad, prevRes.correctionRad, 1e-6,
                   "Duplicate timestamp during filterMode==0 decay must preserve correction" );

        for ( int i = 0; i < 2; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            prevRes = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        }
        check( std::abs( prevRes.correctionRad * k_rad2deg ) > 20.0,
               "After 3 frames of disconnect decay, residual correction should still be > 20 deg" );

        // Waist reconnects while lockLeft == 0 -> must NOT teleport from -26 deg to 0 in 1 frame!
        for ( int i = 0; i < 120; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            auto r = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
            const double stepDeg = std::abs( r.correctionRad - prevRes.correctionRad ) * k_rad2deg;
            check( stepDeg < 4.0,
                   "Waist recovery with residual correction while unlocked must blend smoothly (no 1-frame snap)" );
            check( std::abs( r.outAngularVelocity.y * k_rad2deg ) < 350.0,
                   "Waist recovery blend must not inject extreme prediction angular velocity spike" );
            prevRes = r;
        }
        checkNear( prevRes.correctionRad, 0.0, 0.01, "Residual correction must eventually reach 0" );
    }

    // Subcase C: ActiveLock carrying -35 deg + 78ms waist gap -> no rapid exp(-dt/0.12) twitch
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
        auto prevRes = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );

        for ( int i = 0; i < 10; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            if ( i >= 7 )
            {
                coord.onWaistPose( id, up, t, true );
            }
            auto r = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
            checkNear( r.correctionRad * k_rad2deg, -35.0, 0.3,
                       "ActiveLock must hold -35 deg cleanly across a 78ms waist packet gap" );
            prevRes = r;
        }
    }
}

void testFootStutterWithActiveCorrectionPreservesContinuity()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;

    // Case A: ActiveLock at -35 deg hits a 122ms foot stutter -> keeps -35 deg without snapping to 0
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
        auto locked = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        checkNear( locked.correctionRad * k_rad2deg, -35.0, 0.3, "Should lock at -35 deg before stutter" );

        // 11 missed foot frames (~122ms stutter) while waist and overlay keep running
        for ( int i = 0; i < 11; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
        }

        // First foot pose after 122ms stutter arrives at +45 deg with a 450 deg/s raw IMU yaw spike
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        const Vec3 spikeVel{ 0.15, 450.0 * k_deg2rad, -0.25 };
        const Vec3 spikeAcc{ 1.0, 20.0, -1.0 };
        auto rec = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 45.0 * k_deg2rad ), id, {}, spikeVel, spikeAcc );
        check( rec.modified, "Foot recovery with active -35 deg correction must stay modified" );
        checkNear( rec.correctionRad * k_rad2deg, -35.0, 0.3,
                   "122ms foot stutter must NOT wipe -35 deg correction to 0 in a single frame" );
        checkNear( rec.outAngularVelocity.y * k_rad2deg, 0.0, 0.5,
                   "Gap recovery first frame must suppress 450 deg/s raw IMU yaw spike to match held pose" );
        checkNear( rec.outAngularVelocity.x, spikeVel.x, 1e-6, "Gap recovery must preserve pitch velocity" );
        checkNear( rec.outAngularVelocity.z, spikeVel.z, 1e-6, "Gap recovery must preserve roll velocity" );
        checkNear( rec.outAngularAcceleration.y, 0.0, 1e-6, "Gap recovery while locked must suppress yaw angular accel" );

        // Next frame: foot turns +5 deg (45 -> 50) -> incremental lock adds -5 deg (-35 -> -40)
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto next = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 50.0 * k_deg2rad ), id, {}, {}, {} );
        checkNear( next.correctionRad * k_rad2deg, -40.0, 0.5,
                   "After stutter rebase, incremental tracking must resume from -35 deg" );
    }

    // Case B: Lock released during 122ms foot stutter -> smoothly releases instead of snapping to 0
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );

        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );

        ipc.lockLeft = 0;
        for ( int i = 0; i < 11; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
        }

        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        // Foot lifted during stutter -> transitions smoothly into AirBlend and advances over clamped 0.10s dt
        auto prevRes = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, { 0.0, 0.12, 0.0 },
            { 0.0, 450.0 * k_deg2rad, 0.0 }, {} );
        check( prevRes.correctionRad * k_rad2deg < -15.0 && prevRes.correctionRad * k_rad2deg > -35.0,
               "Unlocked lifted stutter recovery must advance AirBlend smoothly without snapping to 0" );
        check( std::abs( prevRes.outAngularVelocity.y * k_rad2deg ) < 220.0,
               "Unlocked stutter recovery must suppress 450 deg/s raw yaw spike and match blend rate" );
        for ( int i = 0; i < 30; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            auto r = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, { 0.0, 0.12, 0.0 }, {}, {} );
            const double stepDeg = std::abs( r.correctionRad - prevRes.correctionRad ) * k_rad2deg;
            check( stepDeg < 4.5, "Post-stutter AirBlend must release smoothly without a snap" );
            prevRes = r;
        }
        checkNear( prevRes.correctionRad, 0.0, 0.01, "Post-stutter AirBlend must reach 0" );
    }
}

void testBlendOutRejectsRawYawSpikeAndTinyDtBurst()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;

    // 1. Noisy raw IMU yaw velocity (+/-450 deg/s) during AirBlend must not leak into prediction
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift ), true, hb );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );

        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, 30.0 * k_deg2rad ), id, {}, {}, {} );

        // Lift foot and release lock -> AirBlend while foot yaw is steady
        ipc.lockLeft = 0;
        for ( int i = 0; i < 20; ++i )
        {
            t += dt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            const Vec3 noisyVel{ 0.0, ( i % 2 == 0 ? 450.0 : -450.0 ) * k_deg2rad, 0.0 };
            auto r = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 30.0 * k_deg2rad ), id, { 0.0, 0.12, 0.0 }, noisyVel, {} );
            if ( r.modified )
            {
                check( std::abs( r.outAngularVelocity.y * k_rad2deg ) < 260.0,
                       "AirBlend must reject +/-450 deg/s raw IMU yaw velocity spikes" );
            }
        }
    }

    // 2. Sub-2ms USB packet burst (0.2ms) with small pose jitter while clamped at maxCorr must not explode yaw rate
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        ipc.maxCorrectionRad = static_cast<float>( 20.0 * k_deg2rad );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );

        // Saturate clamp at -20 deg
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, 30.0 * k_deg2rad ), id, {}, {}, {} );

        // Steady frame at 30 deg so sampled footYawRate is 0
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, fromAxisAngle( up, 30.0 * k_deg2rad ), id, {}, {}, {} );

        // 0.2ms burst packet with 0.2 deg jitter (naive finite diff would be 1000 deg/s!)
        t += 0.0002;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto burst = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 30.2 * k_deg2rad ), id, {}, {}, {} );
        check( std::abs( burst.outAngularVelocity.y * k_rad2deg ) < 50.0,
               "Sub-2ms USB packet burst with 0.2 deg jitter must not explode predicted yaw velocity" );
    }
}

void testContinuousSlowSamplesDecayAndRelease()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;
    const double slowDt = 0.12; // 120ms (>= 100ms k_maxSampleIntervalSec on every sample)

    auto buildLockedMinus35 = [&]( AnkleDriverCoordinator& coord, AnkleLockIPC& ipc, double& t, uint32_t& hb ) {
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        coord.processFootPose( true, ipc, t, id, id, id, {}, {}, {} );
        t += dt;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto locked = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        check( locked.correctionRad * k_rad2deg < -30.0, "Setup must lock past -30 deg" );
    };

    // Subcase A: Feature disabled (filterMode = Off) while foot only reports every 120ms for 3s
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        buildLockedMinus35( coord, ipc, t, hb );

        ipc.filterMode = static_cast<uint8_t>( AnkleFilterMode::Off );
        ipc.lockLeft = 0;
        AnkleDriverCoordinator::FootPoseResult last{};
        for ( int i = 0; i < 25; ++i ) // 25 * 120ms = 3.0s
        {
            t += slowDt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            last = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {},
                { 0.0, 450.0 * k_deg2rad, 0.0 }, {} );
            if ( last.modified )
            {
                check( std::abs( last.outAngularVelocity.y * k_rad2deg ) < 260.0,
                       "Slow-sample decay must not leak 450 deg/s raw yaw spike" );
            }
        }
        checkNear( last.correctionRad, 0.0, 0.005,
                   "Disabling ankle lock under continuous 120ms foot samples must decay to 0 within 3s" );
        check( !last.modified, "After decaying to 0 under slow samples, pose must pass through unmodified" );
    }

    // Subcase B: OVRAS heartbeat stops while foot only reports every 120ms for 3s
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );
        buildLockedMinus35( coord, ipc, t, hb );

        AnkleDriverCoordinator::FootPoseResult last{};
        for ( int i = 0; i < 25; ++i ) // 3.0s with frozen heartbeat
        {
            t += slowDt;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            last = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        }
        checkNear( last.correctionRad, 0.0, 0.005,
                   "Stopped OVRAS heartbeat under continuous 120ms foot samples must decay to 0 within 3s" );
        check( !last.modified, "After heartbeat timeout decay under slow samples, pose must pass through" );
    }

    // Subcase C: Lock released (planted) under continuous 120ms foot samples -> PendingLift -> TimeoutBlend -> 0
    {
        AnkleDriverCoordinator coord;
        double t = 0.0;
        uint32_t hb = 1;
        auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::ComboDampedLift ), true, hb );
        buildLockedMinus35( coord, ipc, t, hb );

        ipc.lockLeft = 0;
        AnkleDriverCoordinator::FootPoseResult last{};
        for ( int i = 0; i < 32; ++i ) // 32 * 120ms = 3.84s (covers 1.8s PendingLift + ~0.8s TimeoutBlend)
        {
            t += slowDt;
            ipc.heartbeat = ++hb;
            coord.syncOverlayAndDevices( ipc, t );
            coord.onWaistPose( id, up, t, true );
            last = coord.processFootPose(
                true, ipc, t, id, fromAxisAngle( up, 35.0 * k_deg2rad ), id, {}, {}, {} );
        }
        checkNear( last.correctionRad, 0.0, 0.005,
                   "Unlocked PendingLift/TimeoutBlend under continuous 120ms foot samples must reach 0" );
        check( last.state == FootFilterState::Normal, "Slow-sample timeout release must finish in Normal state" );
    }
}

void testDuplicatePacketDuringHardLockPreservesCancellation()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    const double dt = 1.0 / 90.0;
    const double footRate = 100.0 * k_deg2rad;

    AnkleDriverCoordinator coord;
    double t = 0.0;
    uint32_t hb = 1;
    auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, hb );

    // Turn foot steadily at +100 deg/s while waist stays at 0 -> hard lock keeps output yaw velocity at 0 deg/s
    double footYaw = 0.0;
    for ( int i = 0; i < 5; ++i )
    {
        t = i * dt;
        footYaw = footRate * t;
        ipc.heartbeat = ++hb;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( id, up, t, true );
        auto res = coord.processFootPose(
            true, ipc, t, id, fromAxisAngle( up, footYaw ), id, {}, { 0.0, footRate, 0.0 }, {} );
        if ( i >= 1 )
        {
            checkNear( res.outAngularVelocity.y * k_rad2deg, 0.0, 0.5,
                       "Hard lock against +100 deg/s foot rotation must output 0 deg/s predicted yaw velocity" );
        }
    }

    // Duplicate pose arrives 0.2ms later with identical foot orientation -> MUST stay 0 deg/s (NOT spike to 100 deg/s!)
    t += 0.0002;
    ipc.heartbeat = ++hb;
    coord.syncOverlayAndDevices( ipc, t );
    coord.onWaistPose( id, up, t, true );
    auto dup = coord.processFootPose(
        true, ipc, t, id, fromAxisAngle( up, footYaw ), id, {}, { 0.0, footRate, 0.0 }, {} );
    checkNear( dup.outAngularVelocity.y * k_rad2deg, 0.0, 0.5,
               "0.2ms duplicate pose packet during hard lock must preserve canceling rates (0 deg/s, not 100 deg/s)" );
}

void testShortPacketsEstablishPredictedYawRate()
{
    const Vec3 up{ 0.0, 1.0, 0.0 };
    const Quat id{};
    AnkleDriverCoordinator coord;
    auto ipc = makeIpc( 3, 4, static_cast<uint8_t>( AnkleFilterMode::LiftGatedOnly ), true, 1 );
    coord.syncOverlayAndDevices( ipc, 0.0 );
    coord.onWaistPose( id, up, 0.0, true );
    coord.processFootPose( true, ipc, 0.0, id, id, id, {}, {}, {} );

    constexpr double duplicateTime = 0.0002;
    ipc.heartbeat = 2;
    coord.syncOverlayAndDevices( ipc, duplicateTime );
    coord.onWaistPose( id, up, duplicateTime, true );
    const auto duplicate = coord.processFootPose(
        true, ipc, duplicateTime, id, id, id, {}, { 0.0, 450.0 * k_deg2rad, 0.0 }, {} );
    check( duplicate.modified, "The first duplicate after seeding must stay in hard lock" );
    checkNear( duplicate.outAngularVelocity.y, 0.0, 1e-6,
               "A first short duplicate must not inject raw yaw before a measured rate is available" );

    constexpr double step = 0.001;
    const double rate = 30.0 * k_deg2rad;
    for ( int sample = 1; sample <= 8; ++sample )
    {
        const double t = duplicateTime + sample * step;
        const auto pose = fromAxisAngle( up, sample * step * rate );
        ipc.heartbeat = static_cast<uint32_t>( sample + 2 );
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( pose, up, t, true );
        const auto result = coord.processFootPose( true, ipc, t, id, pose, id, {}, {}, {} );
        // The first published rate may still include the 0.2 ms stationary interval.
        if ( sample >= 6 )
        {
            checkNear( result.outAngularVelocity.y * k_rad2deg, 30.0, 0.5,
                       "Consecutive short packets must build a fresh sampled yaw rate" );
        }
    }
}

void testDriverModeSwitch()
{
    static_assert( sizeof( AnkleLockIPC ) == 92 && offsetof( AnkleLockIPC, driverHeartbeat ) == 72,
                   "Driver mode must fit the existing v1 mapping" );
    const Vec3 up{ 0, 1, 0 };
    const Quat worldFromDriver = fromAxisAngle( { 0, 0, 1 }, 0.37 );
    const Quat mount = multiplyQuat( fromAxisAngle( { 0, 0, 1 }, 1.57 ),
                                     fromAxisAngle( { 1, 0, 0 }, 0.6 ) );
    auto ipc = makeIpc( 3, 4, 1, true, 1 );
    check( ipc.driverMode == AnkleDriverMode::SteamVR, "Existing mappings default to SteamVR" );
    AnkleDriverCoordinator coord;
    for ( int i = 0; i <= 40; ++i )
    {
        const double t = i * 0.01;
        const bool local = i >= 10 && i < 30;
        ipc.driverMode = local ? AnkleDriverMode::OpenHouse : AnkleDriverMode::SteamVR;
        ++ipc.heartbeat;
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( {}, up, t, true );
        const Quat pose = multiplyQuat( fromAxisAngle( up, t ), mount );
        const Quat rot = multiplyQuat( conjugateQuat( worldFromDriver ), pose );
        const auto frame = local ? pose : worldFromDriver;
        const Vec3 v = rotateVec( conjugateQuat( frame ), { 3, 1, -2 } );
        const Vec3 a = rotateVec( conjugateQuat( frame ), { -4, 5, 6 } );
        const auto r = coord.processFootPose( true, ipc, t, worldFromDriver, rot,
                                               conjugateQuat( mount ), {}, v, a );
        if ( !i ) continue;
        checkNear( r.correctionRad, -t, 1e-6, "Mode change must preserve active correction" );
        const auto out = rotateVec( frame, r.outAngularVelocity );
        const auto acc = rotateVec( frame, r.outAngularAcceleration );
        checkNear( out.x, 3, 1e-6, "Preserve swing X across driver modes" );
        checkNear( out.z, -2, 1e-6, "Preserve swing Z across driver modes" );
        checkNear( out.y, 0, 1e-6, "Cancel only standing yaw in both frames" );
        checkNear( acc.x, -4, 1e-6, "Preserve swing acceleration X" );
        checkNear( acc.z, 6, 1e-6, "Preserve swing acceleration Z" );
        checkNear( acc.y, 0, 1e-6, "Cancel yaw acceleration" );
        const auto other = coord.processFootPose( false, ipc, t, worldFromDriver,
                                                   rot, conjugateQuat( mount ), {}, v, a );
        check( !other.modified, "Other foot must pass through when switching drivers" );
    }
}

void testTransportTiming()
{
    // Pose sample time and USB delivery time are deliberately independent.
    struct Event { double sample, receipt; bool waist; };
    for ( const int hz : { 45, 60, 72 } )
    {
        for ( const auto mode : { AnkleDriverMode::SteamVR, AnkleDriverMode::OpenHouse } )
        {
            std::vector<Event> events;
            for ( int i = 0; i < 3 * hz; ++i )
            {
                const double t = static_cast<double>( i ) / hz;
                events.push_back( { t, t + 0.005 + ( i == hz ? 0.008 : 0.0 ), true } );
            }
            for ( int i = 0; i < 270; ++i )
            {
                const double t = i / 90.0 + 0.001;
                events.push_back( { t, t + 0.005 + ( i >= 135 && i < 180 ? 0.009 : 0.0 ), false } );
            }
            std::stable_sort( events.begin(), events.end(),
                              []( Event a, Event b ) { return a.receipt < b.receipt; } );
            AnkleDriverCoordinator coord;
            auto ipc = makeIpc( 3, 4, 1, true, 1 );
            ipc.driverMode = mode;
            const Vec3 up{ 0, 1, 0 };
            const double speed = 90 * k_deg2rad;
            for ( const auto& event : events )
            {
                const double offset = event.sample - event.receipt;
                ++ipc.heartbeat;
                coord.syncOverlayAndDevices( ipc, event.receipt );
                const auto q = fromAxisAngle( up, speed * event.sample );
                if ( event.waist )
                {
                    coord.onWaistPose( q, up, event.receipt, true, offset );
                    continue;
                }
                auto result = coord.processFootPose( true, ipc, event.receipt, {}, q, {},
                                                     {}, { 0, 8, 0 }, {}, offset );
                if ( event.sample > 0.4 )
                {
                    checkNear( result.outAngularVelocity.y, speed, 1e-5,
                               "Late waist and foot packets must not cause prediction spikes" );
                }
            }
        }
    }
}

void testOffsetDiscontinuity()
{
    AnkleDriverCoordinator coord;
    auto ipc = makeIpc( 3, 4, 1, true, 1 );
    const Vec3 up{ 0, 1, 0 };
    auto frame = [&]( double t, double offset ) {
        coord.syncOverlayAndDevices( ipc, t );
        coord.onWaistPose( {}, up, t, true, offset );
        const auto foot = fromAxisAngle( up, t > 0 ? 0.5 : 0.0 );
        return coord.processFootPose( true, ipc, t, {}, foot, {}, {}, { 0, 8, 0 }, {}, offset );
    };
    frame( 0, -0.005 );
    frame( 0.01, -0.005 );
    double t = 0.01;
    for ( const double offset : { -0.03, -0.03, 0.2, -5.0,
                                 std::numeric_limits<double>::quiet_NaN(), 0.0 } )
    {
        t += 0.01;
        const auto r = frame( t, offset );
        check( r.modified && std::isfinite( r.outAngularVelocity.y ), "Invalid offset must stay finite" );
        checkNear( r.correctionRad, -0.5, 1e-6, "Offset reset must not clear lock" );
        checkNear( r.outAngularVelocity.y, 0.0, 1e-6, "Offset reset must not leak IMU spikes" );
    }
    for ( int i = 8; i < 30; ++i ) frame( i * 0.01, -0.05 );
    const auto expired = frame( 0.31, -0.05 );
    check( expired.state == FootFilterState::Normal && expired.correctionRad > -0.5,
           "Heartbeat watchdog must expire on receipt time" );

    PoseSampleClock clock;
    for ( int i = 0; i < 100; ++i )
    {
        const auto s = clock.update( 0.01 * i, i < 20 ? -0.009 : -0.005, 0.06 );
        if ( i >= 20 )
            check( s.interval >= 0.00999 && s.interval <= 0.0105,
                   "Clock estimate step must be spread across measurements" );
    }
}

} // namespace

int main()
{
    testMountingOffsetInvariance();
    testComboDampingAndLiftGatedUnlock();
    testPivotAndFootReturn();
    testCorrectionLimit();
    testPartialReturnAndTimeout();
    testReturnPrediction();
    testExtremeStopTimeoutFallback();
    testHorizontalSpaceTurnDetector();
    testWaistLivenessDisconnectAndReconnect();
    testPredictionAngularVelocityConsistency();
    testSpaceTurnLatchWithComfortSkip();
    testFootLossAndTimeoutRecovery();
    testAsyncWaistFootSampling();
    testWaistSampleGapDoesNotCatchUp();
    testLockedPredictionRejectsRawYawRateSpike();
    testWaistGapAndRecoveryWithNonZeroCorrectionDoesNotSnap();
    testFootStutterWithActiveCorrectionPreservesContinuity();
    testBlendOutRejectsRawYawSpikeAndTinyDtBurst();
    testContinuousSlowSamplesDecayAndRelease();
    testDuplicatePacketDuringHardLockPreservesCancellation();
    testShortPacketsEstablishPredictedYawRate();
    testDriverModeSwitch();
    testTransportTiming();
    testOffsetDiscontinuity();
    std::cout << "ALL ANKLE FILTER & COORDINATOR TESTS PASSED!\n";
    return 0;
}
