#pragma once

#include "StableSTAnkleIPC.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace stablest
{
struct Quat
{
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3 normalizeVec( Vec3 v )
{
    const double len = std::sqrt( v.x * v.x + v.y * v.y + v.z * v.z );
    if ( len <= 1e-12 || !std::isfinite( len ) )
    {
        return { 0.0, 1.0, 0.0 };
    }
    return { v.x / len, v.y / len, v.z / len };
}

inline double dotVec( Vec3 a, Vec3 b )
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Quat normalizeQuat( Quat q )
{
    const double n = std::sqrt( q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z );
    if ( n <= 1e-12 || !std::isfinite( n ) )
    {
        return { 1.0, 0.0, 0.0, 0.0 };
    }
    return { q.w / n, q.x / n, q.y / n, q.z / n };
}

inline Quat conjugateQuat( Quat q )
{
    return { q.w, -q.x, -q.y, -q.z };
}

inline Quat multiplyQuat( Quat a, Quat b )
{
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

inline Quat fromAxisAngle( Vec3 unitAxis, double angleRad )
{
    const double half = 0.5 * angleRad;
    const double s = std::sin( half );
    return { std::cos( half ), unitAxis.x * s, unitAxis.y * s, unitAxis.z * s };
}

inline Vec3 rotateVec( Quat q, Vec3 v )
{
    const Quat p{ 0.0, v.x, v.y, v.z };
    const Quat r = multiplyQuat( multiplyQuat( q, p ), conjugateQuat( q ) );
    return { r.x, r.y, r.z };
}

// Extract the signed twist angle around `unitAxis` (in [-pi, pi]) from a rotation quaternion `q`.
// Uses exact Swing-Twist decomposition so pitch/roll and arbitrary mounting offsets do not corrupt yaw.
inline double extractTwistAngle( Quat q, Vec3 unitAxis )
{
    q = normalizeQuat( q );
    const double proj = q.x * unitAxis.x + q.y * unitAxis.y + q.z * unitAxis.z;
    const double w = q.w;
    const double norm = std::sqrt( w * w + proj * proj );
    if ( norm <= 1e-12 )
    {
        return 0.0;
    }
    double cw = w / norm;
    double sp = proj / norm;
    if ( cw < 0.0 )
    {
        cw = -cw;
        sp = -sp;
    }
    return 2.0 * std::atan2( sp, cw );
}

// Compute the incremental twist angle around `unitAxis` between previous and current world rotations.
inline double deltaTwistAngle( Quat prevWorld, Quat currWorld, Vec3 unitAxis )
{
    const Quat qStep = multiplyQuat( normalizeQuat( currWorld ),
                                     conjugateQuat( normalizeQuat( prevWorld ) ) );
    return extractTwistAngle( qStep, unitAxis );
}

struct SwingTwistResult
{
    double twistRad = 0.0;
    double swingRad = 0.0;
};

inline SwingTwistResult decomposeSwingTwist( Quat qDelta, Vec3 unitAxis )
{
    qDelta = normalizeQuat( qDelta );
    if ( qDelta.w < 0.0 )
    {
        qDelta = { -qDelta.w, -qDelta.x, -qDelta.y, -qDelta.z };
    }
    const double twistAngle = extractTwistAngle( qDelta, unitAxis );
    const Quat qTwist = fromAxisAngle( unitAxis, twistAngle );
    Quat qSwing = multiplyQuat( qDelta, conjugateQuat( qTwist ) );
    qSwing = normalizeQuat( qSwing );
    const double wClamped = std::clamp( std::abs( qSwing.w ), 0.0, 1.0 );
    const double swingAngle = 2.0 * std::acos( wClamped );
    return { twistAngle, swingAngle };
}

enum class FootFilterState : uint8_t
{
    Normal = 0,
    ActiveLock = 1,
    PendingLift = 2,
    AirBlend = 3,
    TimeoutBlend = 4,
};

struct FootFilterParams
{
    uint8_t filterMode = 3; // 0=Off, 1=LiftGatedOnly, 2=DampingOnly, 3=ComboDampedLift
    bool speedAdaptive = true;
    double turnAngularSpeedRad = 0.0;
    double tauDampSeconds = 1.0;
    double stopTimeoutSeconds = 1.8;
    double liftThresholdMeters = 0.06;
    double maxCorrectionRad = 1.134464; // ~65 deg
};

class FootLiftDetector
{
public:
    void reset()
    {
        m_initialized = false;
        m_floorBaseline = 0.0;
        m_lifted = false;
    }

    bool update( double heightMeters, double dt, double liftThresholdMeters )
    {
        if ( !std::isfinite( heightMeters ) )
        {
            return false;
        }
        const double thresh = std::clamp( liftThresholdMeters, 0.015, 0.25 );
        if ( !m_initialized )
        {
            m_initialized = true;
            m_floorBaseline = heightMeters;
            m_lifted = false;
            return false;
        }
        if ( heightMeters < m_floorBaseline )
        {
            const double alphaDown = 1.0 - std::exp( -dt / 0.06 );
            m_floorBaseline += ( heightMeters - m_floorBaseline ) * alphaDown;
        }
        else if ( heightMeters - m_floorBaseline < thresh * 0.5 )
        {
            const double alphaTrack = 1.0 - std::exp( -dt / 0.40 );
            m_floorBaseline += ( heightMeters - m_floorBaseline ) * alphaTrack;
        }
        else
        {
            const double alphaUp = 1.0 - std::exp( -dt / 4.5 );
            m_floorBaseline += ( heightMeters - m_floorBaseline ) * alphaUp;
        }

        const double above = heightMeters - m_floorBaseline;
        if ( !m_lifted && above >= thresh )
        {
            m_lifted = true;
        }
        else if ( m_lifted && above <= thresh * 0.65 )
        {
            m_lifted = false;
        }
        return m_lifted;
    }

    bool isLifted() const { return m_lifted; }
    double baseline() const { return m_floorBaseline; }

private:
    bool m_initialized = false;
    double m_floorBaseline = 0.0;
    bool m_lifted = false;
};

class SingleFootYawStabilizer
{
public:
    void reset()
    {
        m_state = FootFilterState::Normal;
        m_correctionRad = 0.0;
        m_correctionRateRadPerSec = 0.0;
        m_blendStartRad = 0.0;
        m_blendElapsed = 0.0;
        m_blendDuration = 0.22;
        m_pendingElapsed = 0.0;
        m_hasPrevFoot = false;
        m_lift.reset();
    }

    double update( Quat footWorldQuat,
                   double footHeightMeters,
                   double waistDeltaYawRad,
                   double dt,
                   bool lockRequested,
                   const FootFilterParams& params,
                   Vec3 upAxis )
    {
        dt = std::clamp( dt, 0.0, 0.1 );
        const double prevCorr = m_correctionRad;
        const bool lifted = m_lift.update( footHeightMeters, dt, params.liftThresholdMeters );

        double footDeltaYawRad = 0.0;
        if ( m_hasPrevFoot )
        {
            footDeltaYawRad = deltaTwistAngle( m_prevFootWorld, footWorldQuat, upAxis );
        }
        m_prevFootWorld = normalizeQuat( footWorldQuat );
        m_hasPrevFoot = true;

        auto finish = [&]( double nextCorr ) {
            m_correctionRad = nextCorr;
            if ( dt > 1e-5 )
            {
                m_correctionRateRadPerSec = ( m_correctionRad - prevCorr ) / dt;
            }
            else
            {
                m_correctionRateRadPerSec = 0.0;
            }
            return m_correctionRad;
        };

        if ( params.filterMode == 0 )
        {
            double nextCorr = 0.0;
            if ( std::abs( m_correctionRad ) > 1e-4 && dt > 0.0 )
            {
                nextCorr = m_correctionRad * std::exp( -dt / 0.12 );
            }
            m_state = FootFilterState::Normal;
            return finish( nextCorr );
        }

        const double relDeltaYaw = footDeltaYawRad - waistDeltaYawRad;
        const bool useDamping = ( params.filterMode == 2 || params.filterMode == 3 );
        const bool useLiftGate = ( params.filterMode == 1 || params.filterMode == 3 );
        const double maxCorr = std::clamp( params.maxCorrectionRad, 0.17, 2.09 );

        if ( lockRequested )
        {
            m_state = FootFilterState::ActiveLock;
            m_pendingElapsed = 0.0;

            double nextCorr = m_correctionRad - relDeltaYaw;
            if ( useDamping )
            {
                double tau = std::clamp( params.tauDampSeconds, 0.15, 5.0 );
                if ( params.speedAdaptive )
                {
                    const double speedRatio = std::clamp( params.turnAngularSpeedRad / 1.5707963, 0.35, 1.8 );
                    tau = std::clamp( tau * speedRatio, 0.20, 5.0 );
                }
                if ( dt > 0.0 )
                {
                    nextCorr *= std::exp( -dt / tau );
                }
            }
            nextCorr = std::clamp( nextCorr, -maxCorr, maxCorr );
            return finish( nextCorr );
        }

        if ( m_state == FootFilterState::ActiveLock )
        {
            if ( std::abs( m_correctionRad ) < 0.008 )
            {
                m_state = FootFilterState::Normal;
                return finish( 0.0 );
            }

            if ( useLiftGate )
            {
                if ( lifted )
                {
                    startBlend( FootFilterState::AirBlend, 0.22 );
                }
                else
                {
                    m_state = FootFilterState::PendingLift;
                    m_pendingElapsed = 0.0;
                }
            }
            else
            {
                m_state = FootFilterState::AirBlend;
                m_blendElapsed = 0.0;
            }
        }

        if ( m_state == FootFilterState::PendingLift )
        {
            m_pendingElapsed += dt;
            const double nextCorr = std::clamp( m_correctionRad - relDeltaYaw, -maxCorr, maxCorr );

            if ( lifted )
            {
                m_correctionRad = nextCorr;
                startBlend( FootFilterState::AirBlend, 0.22 );
            }
            else if ( m_pendingElapsed >= std::clamp( params.stopTimeoutSeconds, 0.3, 5.0 ) )
            {
                m_correctionRad = nextCorr;
                const double dur = std::clamp( std::abs( nextCorr ) / 0.7854, 0.75, 1.8 );
                startBlend( FootFilterState::TimeoutBlend, dur );
            }
            return finish( nextCorr );
        }

        if ( m_state == FootFilterState::AirBlend || m_state == FootFilterState::TimeoutBlend )
        {
            if ( !useLiftGate )
            {
                double nextCorr = m_correctionRad;
                if ( dt > 0.0 )
                {
                    nextCorr *= std::exp( -dt / 0.30 );
                }
                if ( std::abs( nextCorr ) < 0.005 )
                {
                    nextCorr = 0.0;
                    m_state = FootFilterState::Normal;
                }
                return finish( nextCorr );
            }

            if ( m_state == FootFilterState::TimeoutBlend && lifted )
            {
                startBlend( FootFilterState::AirBlend, 0.20 );
            }

            m_blendElapsed += dt;
            const double p = std::clamp( m_blendElapsed / m_blendDuration, 0.0, 1.0 );
            const double smooth = p * p * ( 3.0 - 2.0 * p );
            double nextCorr = m_blendStartRad * ( 1.0 - smooth );

            if ( p >= 1.0 )
            {
                nextCorr = 0.0;
                m_state = FootFilterState::Normal;
            }
            return finish( nextCorr );
        }

        m_state = FootFilterState::Normal;
        return finish( 0.0 );
    }

    FootFilterState state() const { return m_state; }
    double correctionRad() const { return m_correctionRad; }
    double correctionRateRadPerSec() const { return m_correctionRateRadPerSec; }
    bool isLifted() const { return m_lift.isLifted(); }
    bool isActivelyStabilizing() const
    {
        return m_state == FootFilterState::ActiveLock
               || m_state == FootFilterState::PendingLift;
    }

private:
    void startBlend( FootFilterState targetState, double durationSec )
    {
        m_state = targetState;
        m_blendStartRad = m_correctionRad;
        m_blendElapsed = 0.0;
        m_blendDuration = std::max( 0.05, durationSec );
    }

    FootFilterState m_state = FootFilterState::Normal;
    double m_correctionRad = 0.0;
    double m_correctionRateRadPerSec = 0.0;
    double m_blendStartRad = 0.0;
    double m_blendElapsed = 0.0;
    double m_blendDuration = 0.22;
    double m_pendingElapsed = 0.0;
    bool m_hasPrevFoot = false;
    Quat m_prevFootWorld{};
    FootLiftDetector m_lift;
};

// Pure-math coordinator shared by driver_stablest_ankle.cpp and unit tests.
// Handles waist liveness/disconnection/reconnection, device index changes, per-foot stabilization,
// and exact prediction angular velocity consistency: omega_out = omega_raw + upDriver * (de/dt).
class AnkleDriverCoordinator
{
public:
    struct FootPoseResult
    {
        bool modified = false;
        double correctionRad = 0.0;
        double correctionRateRadPerSec = 0.0;
        Quat outDriverRotation{};
        Vec3 outAngularVelocity{};
        Vec3 outAngularAcceleration{};
        FootFilterState state = FootFilterState::Normal;
        bool lifted = false;
    };

    static constexpr double k_overlayStaleSec = 0.30;
    static constexpr double k_waistStaleSec = 0.25;
    static constexpr double k_footStaleSec = 0.25;
    static constexpr double k_maxWaistExtrapSec = 0.06;

    void reset()
    {
        m_hasOverlayHeartbeat = false;
        m_lastOverlayHeartbeat = 0;
        m_lastOverlayHeartbeatTimeSec = 0.0;
        m_lastWaistIdx = -1;
        m_lastLeftIdx = -1;
        m_lastRightIdx = -1;
        invalidateWaist();
        onFootInvalid( true );
        onFootInvalid( false );
    }

    void syncOverlayAndDevices( const AnkleLockIPC& snap, double nowSec )
    {
        if ( !m_hasOverlayHeartbeat || snap.heartbeat != m_lastOverlayHeartbeat )
        {
            m_lastOverlayHeartbeat = snap.heartbeat;
            m_lastOverlayHeartbeatTimeSec = nowSec;
            m_hasOverlayHeartbeat = true;
        }

        if ( snap.waistDeviceIndex != m_lastWaistIdx )
        {
            m_lastWaistIdx = snap.waistDeviceIndex;
            invalidateWaist();
        }
        if ( snap.leftFootDeviceIndex != m_lastLeftIdx )
        {
            m_lastLeftIdx = snap.leftFootDeviceIndex;
            onFootInvalid( true );
        }
        if ( snap.rightFootDeviceIndex != m_lastRightIdx )
        {
            m_lastRightIdx = snap.rightFootDeviceIndex;
            onFootInvalid( false );
        }
    }

    void onFootInvalid( bool isLeft )
    {
        if ( isLeft )
        {
            m_leftStab.reset();
            m_hasLeftTime = false;
            m_leftWaistEpoch = 0;
            m_leftLastWaistYaw = 0.0;
        }
        else
        {
            m_rightStab.reset();
            m_hasRightTime = false;
            m_rightWaistEpoch = 0;
            m_rightLastWaistYaw = 0.0;
        }
    }

    void onWaistPose( Quat waistWorldQuat, Vec3 upRaw, double nowSec, bool poseValid )
    {
        if ( !poseValid )
        {
            invalidateWaist();
            return;
        }
        waistWorldQuat = normalizeQuat( waistWorldQuat );
        if ( m_hasValidWaist )
        {
            const double dtW = nowSec - m_lastWaistTimeSec;
            if ( dtW >= k_waistStaleSec || dtW < -1e-4 )
            {
                // Long outage or clock discontinuity: rebuild clean waist reference epoch
                invalidateWaist();
            }
            else if ( dtW > 1e-4 )
            {
                const double dWaist = deltaTwistAngle( m_prevWaistWorld, waistWorldQuat, upRaw );
                if ( std::abs( dWaist ) < 0.8 )
                {
                    m_waistYawMeas += dWaist;
                    const double instVel = dWaist / dtW;
                    ++m_waistSampleCount;
                    if ( m_waistSampleCount <= 2 )
                    {
                        m_waistYawVel = instVel;
                    }
                    else
                    {
                        const double alpha = 1.0 - std::exp( -dtW / 0.015 );
                        m_waistYawVel += ( instVel - m_waistYawVel ) * alpha;
                    }
                    m_prevWaistWorld = waistWorldQuat;
                    m_lastWaistTimeSec = nowSec;
                }
                return;
            }
            else
            {
                // Duplicate timestamp sample: refresh quaternion only
                m_prevWaistWorld = waistWorldQuat;
                return;
            }
        }

        // First valid waist sample of a new epoch
        ++m_waistEpoch;
        m_waistYawMeas = 0.0;
        m_waistYawVel = 0.0;
        m_waistSampleCount = 1;
        m_prevWaistWorld = waistWorldQuat;
        m_lastWaistTimeSec = nowSec;
        m_hasValidWaist = true;
    }

    bool isWaistAlive( int32_t waistDeviceIndex, double nowSec ) const
    {
        return waistDeviceIndex >= 0
               && m_hasValidWaist
               && ( nowSec - m_lastWaistTimeSec ) < k_waistStaleSec;
    }

    double sampleWaistYaw( double nowSec ) const
    {
        if ( !m_hasValidWaist )
        {
            return 0.0;
        }
        const double extrapDt = std::clamp( nowSec - m_lastWaistTimeSec, 0.0, k_maxWaistExtrapSec );
        return m_waistYawMeas + m_waistYawVel * extrapDt;
    }

    FootPoseResult processFootPose( bool isLeft,
                                    const AnkleLockIPC& snap,
                                    double nowSec,
                                    Quat qWfd,
                                    Quat qRot,
                                    Quat qDfh,
                                    Vec3 pWorld,
                                    Vec3 rawAngVel,
                                    Vec3 rawAngAcc )
    {
        FootPoseResult res;
        res.outDriverRotation = qRot;
        res.outAngularVelocity = rawAngVel;
        res.outAngularAcceleration = rawAngAcc;

        const bool overlayAlive
            = m_hasOverlayHeartbeat && ( nowSec - m_lastOverlayHeartbeatTimeSec ) < k_overlayStaleSec;
        const bool waistAlive = isWaistAlive( snap.waistDeviceIndex, nowSec );
        if ( !waistAlive && m_hasValidWaist
             && ( nowSec - m_lastWaistTimeSec ) >= k_waistStaleSec )
        {
            invalidateWaist();
        }

        const Vec3 upRaw = snap.hasFloorBasis
                               ? normalizeVec( { snap.upVecRaw[0], snap.upVecRaw[1], snap.upVecRaw[2] } )
                               : Vec3{ 0.0, 1.0, 0.0 };
        const Quat qWorld = multiplyQuat( qWfd, multiplyQuat( qRot, qDfh ) );
        const double footHeight = dotVec( upRaw, pWorld )
                                  + ( snap.hasFloorBasis ? static_cast<double>( snap.floorOffsetRaw ) : 0.0 );

        FootFilterParams params;
        // If overlay or waist tracker is unavailable, switch filter to Off so any active correction
        // decays smoothly to 0 instead of freezing the foot to a static world heading.
        params.filterMode = ( overlayAlive && waistAlive ) ? snap.filterMode : 0;
        params.speedAdaptive = ( snap.speedAdaptiveDamping != 0 );
        params.turnAngularSpeedRad = snap.turnAngularSpeedRad;
        params.tauDampSeconds = snap.tauDampSeconds > 0.05f ? snap.tauDampSeconds : 1.0;
        params.stopTimeoutSeconds = snap.stopTimeoutSeconds > 0.2f ? snap.stopTimeoutSeconds : 1.8;
        params.liftThresholdMeters = snap.liftThresholdMeters > 0.01f ? snap.liftThresholdMeters : 0.06;
        params.maxCorrectionRad = snap.maxCorrectionRad > 0.1f ? snap.maxCorrectionRad : 1.134464;

        SingleFootYawStabilizer& stab = isLeft ? m_leftStab : m_rightStab;
        bool& hasTime = isLeft ? m_hasLeftTime : m_hasRightTime;
        double& lastTime = isLeft ? m_lastLeftTimeSec : m_lastRightTimeSec;
        uint64_t& footWaistEpoch = isLeft ? m_leftWaistEpoch : m_rightWaistEpoch;
        double& footLastWaistYaw = isLeft ? m_leftLastWaistYaw : m_rightLastWaistYaw;

        // Rebuild foot pose, timestamp, and waist reference cleanly after explicit tracking loss
        // or long sample outage (>= k_footStaleSec) so recovery never injects an outage angle jump.
        const bool footNeedsReseed
            = !hasTime || ( ( nowSec - lastTime ) >= k_footStaleSec ) || ( nowSec < lastTime );
        if ( footNeedsReseed )
        {
            stab.reset();
            lastTime = nowSec;
            hasTime = true;
            if ( waistAlive )
            {
                footLastWaistYaw = sampleWaistYaw( nowSec );
                footWaistEpoch = m_waistEpoch;
            }
            else
            {
                footWaistEpoch = 0;
                footLastWaistYaw = 0.0;
            }

            FootFilterParams seedParams = params;
            seedParams.filterMode = 0;
            stab.update( qWorld, footHeight, 0.0, 1.0 / 90.0, false, seedParams, upRaw );
            res.modified = false;
            res.correctionRad = 0.0;
            res.correctionRateRadPerSec = 0.0;
            res.state = stab.state();
            res.lifted = stab.isLifted();
            return res;
        }

        const double dt = nowSec - lastTime;
        lastTime = nowSec;

        double waistDelta = 0.0;
        if ( waistAlive )
        {
            const double currWaistYaw = sampleWaistYaw( nowSec );
            if ( footWaistEpoch == m_waistEpoch )
            {
                waistDelta = currWaistYaw - footLastWaistYaw;
            }
            else
            {
                // First foot sample after waist reconnected: sync baseline with zero jump
                footWaistEpoch = m_waistEpoch;
                waistDelta = 0.0;
            }
            footLastWaistYaw = currWaistYaw;
        }
        else
        {
            footWaistEpoch = 0;
        }

        const bool rawLockReq = isLeft ? ( snap.lockLeft != 0 ) : ( snap.lockRight != 0 );
        const bool lockReq = overlayAlive && waistAlive && rawLockReq;

        const double corrRad = stab.update( qWorld, footHeight, waistDelta, dt, lockReq, params, upRaw );
        const double corrRate = stab.correctionRateRadPerSec();

        res.correctionRad = corrRad;
        res.correctionRateRadPerSec = corrRate;
        res.state = stab.state();
        res.lifted = stab.isLifted();

        if ( std::abs( corrRad ) <= 1e-5 && std::abs( corrRate ) <= 1e-4 )
        {
            res.modified = false;
            return res;
        }

        const Vec3 upDriver = normalizeVec( rotateVec( conjugateQuat( qWfd ), upRaw ) );
        const Quat qCorr = fromAxisAngle( upDriver, corrRad );
        res.outDriverRotation = normalizeQuat( multiplyQuat( qCorr, qRot ) );

        // Exact angular velocity consistency:
        // Since q_out(t) = R_up(e(t)) * q_raw(t), the spatial angular velocity adds exactly upDriver * (de/dt).
        // Pitch and roll components orthogonal to upDriver remain 100% preserved.
        res.outAngularVelocity = {
            rawAngVel.x + upDriver.x * corrRate,
            rawAngVel.y + upDriver.y * corrRate,
            rawAngVel.z + upDriver.z * corrRate,
        };

        // Scale down only the vertical angular acceleration component when actively opposing raw yaw motion
        // so prediction does not overshoot; pitch/roll angular acceleration remains untouched.
        if ( stab.isActivelyStabilizing() )
        {
            const double rawYawVel = dotVec( rawAngVel, upDriver );
            const double outYawVel = rawYawVel + corrRate;
            double accKeepRatio = 1.0;
            if ( std::abs( rawYawVel ) > 0.05 )
            {
                accKeepRatio = std::clamp( outYawVel / rawYawVel, 0.0, 1.0 );
            }
            else if ( std::abs( corrRate ) > 0.05 )
            {
                accKeepRatio = 0.0;
            }
            const double aaYaw = dotVec( rawAngAcc, upDriver );
            const double deltaAa = aaYaw * ( accKeepRatio - 1.0 );
            res.outAngularAcceleration = {
                rawAngAcc.x + upDriver.x * deltaAa,
                rawAngAcc.y + upDriver.y * deltaAa,
                rawAngAcc.z + upDriver.z * deltaAa,
            };
        }

        res.modified = true;
        return res;
    }

private:
    void invalidateWaist()
    {
        m_hasValidWaist = false;
        m_lastWaistTimeSec = 0.0;
        m_waistYawMeas = 0.0;
        m_waistYawVel = 0.0;
        m_waistSampleCount = 0;
        ++m_waistEpoch;
    }

    bool m_hasOverlayHeartbeat = false;
    uint32_t m_lastOverlayHeartbeat = 0;
    double m_lastOverlayHeartbeatTimeSec = 0.0;

    int32_t m_lastWaistIdx = -1;
    int32_t m_lastLeftIdx = -1;
    int32_t m_lastRightIdx = -1;

    bool m_hasValidWaist = false;
    Quat m_prevWaistWorld{};
    double m_lastWaistTimeSec = 0.0;
    double m_waistYawMeas = 0.0;
    double m_waistYawVel = 0.0;
    uint32_t m_waistSampleCount = 0;
    uint64_t m_waistEpoch = 1;

    bool m_hasLeftTime = false;
    bool m_hasRightTime = false;
    double m_lastLeftTimeSec = 0.0;
    double m_lastRightTimeSec = 0.0;
    uint64_t m_leftWaistEpoch = 0;
    uint64_t m_rightWaistEpoch = 0;
    double m_leftLastWaistYaw = 0.0;
    double m_rightLastWaistYaw = 0.0;

    SingleFootYawStabilizer m_leftStab;
    SingleFootYawStabilizer m_rightStab;
};

// SpaceTurn direction latch that preserves hold across scheduled comfort-skip frames even when
// frame intervals stretch (e.g. 9ms -> 22ms), while clearing immediately on hand release,
// tracking loss, or genuine pause after sampled frames.
class SpaceTurnLatch
{
public:
    static constexpr double k_pauseHoldSec = 0.09;
    static constexpr double k_maxUnseenSampleSec = 0.60;

    void reset()
    {
        m_dir = 0;
        m_pauseRemainingSec = 0.0;
        m_lastSpeedRad = 0.0;
        m_elapsedSinceSampleSec = 0.0;
        m_skippedFramesSinceSample = 0;
        m_hasSampled = false;
    }

    void update( bool handHeld,
                 bool trackingLostThisFrame,
                 bool sampledThisFrame,
                 double handYawDeltaRad,
                 double dt,
                 unsigned comfortSkipFrames )
    {
        dt = std::clamp( dt, 1e-4, 0.1 );
        if ( !handHeld || trackingLostThisFrame )
        {
            reset();
            return;
        }

        m_elapsedSinceSampleSec += dt;

        if ( sampledThisFrame )
        {
            const double expectedInterval
                = static_cast<double>( comfortSkipFrames + 1u ) * dt;
            const double sampleDt = m_hasSampled
                                        ? std::max( m_elapsedSinceSampleSec, dt )
                                        : std::max( m_elapsedSinceSampleSec, expectedInterval );
            m_hasSampled = true;
            m_elapsedSinceSampleSec = 0.0;
            m_skippedFramesSinceSample = 0;

            const double instSpeed = std::abs( handYawDeltaRad ) / sampleDt;
            if ( instSpeed > 0.08 ) // ~4.5 deg/s
            {
                m_dir = ( handYawDeltaRad > 0.0 ) ? 1 : -1;
                m_pauseRemainingSec = k_pauseHoldSec;
                m_lastSpeedRad = instSpeed;
                return;
            }

            // Genuine sampled frame with negligible hand movement -> drain pause hold budget
            if ( m_pauseRemainingSec > 0.0 )
            {
                m_pauseRemainingSec = std::max( 0.0, m_pauseRemainingSec - sampleDt );
                if ( m_pauseRemainingSec == 0.0 )
                {
                    m_dir = 0;
                    m_lastSpeedRad = 0.0;
                }
            }
            return;
        }

        // Unsampled frame (comfort skip): count skipped frames rather than guessing future dt.
        // Hold unconditionally throughout the scheduled comfortSkipFrames window (up to safety cap).
        ++m_skippedFramesSinceSample;
        if ( m_skippedFramesSinceSample <= comfortSkipFrames
             && m_elapsedSinceSampleSec < k_maxUnseenSampleSec )
        {
            return;
        }

        // Scheduled sample is overdue or exceeded safety cap -> drain pause hold / clear
        if ( m_elapsedSinceSampleSec >= k_maxUnseenSampleSec )
        {
            m_dir = 0;
            m_pauseRemainingSec = 0.0;
            m_lastSpeedRad = 0.0;
            return;
        }

        if ( m_pauseRemainingSec > 0.0 )
        {
            m_pauseRemainingSec = std::max( 0.0, m_pauseRemainingSec - dt );
            if ( m_pauseRemainingSec == 0.0 )
            {
                m_dir = 0;
                m_lastSpeedRad = 0.0;
            }
        }
    }

    int direction() const { return m_dir; }
    double speedRad() const { return m_lastSpeedRad; }

private:
    int m_dir = 0;
    double m_pauseRemainingSec = 0.0;
    double m_lastSpeedRad = 0.0;
    double m_elapsedSinceSampleSec = 0.0;
    unsigned m_skippedFramesSinceSample = 0;
    bool m_hasSampled = false;
};

class HorizontalSpaceTurnDetector
{
public:
    struct Output
    {
        int direction = 0;
        double yawSpeedRad = 0.0;
        double tiltSpeedRad = 0.0;
    };

    void reset()
    {
        m_hasPrev = false;
        m_holdDirection = 0;
        m_holdRemainingSec = 0.0;
    }

    Output update( Quat standingToRawQuat,
                   double dt,
                   bool hasStaticSpaceTilt,
                   double minYawSpeedRadPerSec,
                   double maxTiltSpeedRadPerSec = 0.05236,
                   double releaseDebounceSec = 0.12 )
    {
        Output out;
        standingToRawQuat = normalizeQuat( standingToRawQuat );
        if ( !m_hasPrev || dt <= 1e-5 || dt > 0.25 )
        {
            m_prevQuat = standingToRawQuat;
            m_hasPrev = true;
            m_holdDirection = 0;
            m_holdRemainingSec = 0.0;
            return out;
        }

        const Quat qDelta = multiplyQuat( standingToRawQuat, conjugateQuat( m_prevQuat ) );
        m_prevQuat = standingToRawQuat;

        const Vec3 yUp{ 0.0, 1.0, 0.0 };
        const auto st = decomposeSwingTwist( qDelta, yUp );

        if ( std::abs( st.twistRad ) > 0.7854 || st.swingRad > 0.5236 )
        {
            m_holdDirection = 0;
            m_holdRemainingSec = 0.0;
            return out;
        }

        out.yawSpeedRad = st.twistRad / dt;
        out.tiltSpeedRad = st.swingRad / dt;

        const bool pureHorizontal = !hasStaticSpaceTilt
                                    && ( out.tiltSpeedRad <= maxTiltSpeedRadPerSec )
                                    && ( std::abs( out.yawSpeedRad ) >= minYawSpeedRadPerSec );

        if ( pureHorizontal )
        {
            m_holdDirection = ( out.yawSpeedRad > 0.0 ) ? 1 : -1;
            m_holdRemainingSec = releaseDebounceSec;
        }
        else if ( hasStaticSpaceTilt || out.tiltSpeedRad > maxTiltSpeedRadPerSec )
        {
            m_holdDirection = 0;
            m_holdRemainingSec = 0.0;
        }
        else if ( m_holdRemainingSec > 0.0 )
        {
            m_holdRemainingSec = std::max( 0.0, m_holdRemainingSec - dt );
            if ( m_holdRemainingSec == 0.0 )
            {
                m_holdDirection = 0;
            }
        }

        out.direction = m_holdDirection;
        return out;
    }

private:
    bool m_hasPrev = false;
    Quat m_prevQuat{};
    int m_holdDirection = 0;
    double m_holdRemainingSec = 0.0;
};

} // namespace stablest
