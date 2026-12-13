#pragma once

#include "StableSTAnkleIPC.h"

#include <algorithm>
#include <array>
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

constexpr double k_halfTurnRad = 3.141592653589793;
constexpr double k_defaultCorrectionLimitRad = k_halfTurnRad / 2.0;

struct FootFilterParams
{
    uint8_t filterMode = 3; // 0=Off, 1=LiftGatedOnly, 2=DampingOnly, 3=ComboDampedLift
    bool speedAdaptive = true;
    double turnAngularSpeedRad = 0.0;
    double tauDampSeconds = 1.0;
    double stopTimeoutSeconds = 1.8;
    double liftThresholdMeters = 0.06;
    double maxCorrectionRad = k_defaultCorrectionLimitRad;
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
    static constexpr double k_maxSampleIntervalSec = 0.10;
    static constexpr double k_minRateDtSec = 0.002;

    void reset()
    {
        m_state = FootFilterState::Normal;
        m_correctionRad = 0.0;
        m_lockGapRad = 0.0;
        m_returning = false;
        resetYawRates();
        m_blendElapsed = 0.0;
        m_blendDuration = 0.22;
        m_pendingElapsed = 0.0;
        m_hasPrevFoot = false;
        m_lift.reset();
    }

    void rebaseFootYaw( Quat footWorldQuat )
    {
        m_prevFootWorld = normalizeQuat( footWorldQuat );
        m_hasPrevFoot = true;
        resetYawRates();
    }

    double update( Quat footWorldQuat,
                   double footHeightMeters,
                   double waistDeltaYawRad,
                   double dt,
                   bool lockRequested,
                   const FootFilterParams& params,
                   Vec3 upAxis,
                   bool holdRelativeYaw = false,
                   double sampleIntervalSec = -1.0 )
    {
        dt = std::clamp( dt, 0.0, k_maxSampleIntervalSec );
        const double prevCorr = m_correctionRad;
        m_returning = false;
        const bool lifted = m_lift.update( footHeightMeters, dt, params.liftThresholdMeters );

        const bool hadPrevFoot = m_hasPrevFoot;
        double footDeltaYawRad = 0.0;
        if ( hadPrevFoot )
        {
            footDeltaYawRad = deltaTwistAngle( m_prevFootWorld, footWorldQuat, upAxis );
        }
        m_prevFootWorld = normalizeQuat( footWorldQuat );
        m_hasPrevFoot = true;

        auto finish = [&]( double nextCorr ) {
            m_correctionRad = nextCorr;
            if ( hadPrevFoot )
            {
                // Publish the two rates together, over the same measured interval.
                // A burst of short packets must eventually produce a fresh estimate.
                // Release timers run on receipt time. A foot that remains
                // planted in PendingLift still follows the sampled waist.
                const bool followsWaist = m_state == FootFilterState::PendingLift || m_returning;
                m_rateElapsedSec += followsWaist && sampleIntervalSec >= 0.0 ? sampleIntervalSec : dt;
                m_rateFootDeltaRad += footDeltaYawRad;
                m_rateCorrectionDeltaRad += nextCorr - prevCorr;
                if ( m_rateElapsedSec >= k_minRateDtSec )
                {
                    m_footYawRateRadPerSec = m_rateFootDeltaRad / m_rateElapsedSec;
                    m_correctionRateRadPerSec = m_rateCorrectionDeltaRad / m_rateElapsedSec;
                    m_rateElapsedSec = 0.0;
                    m_rateFootDeltaRad = 0.0;
                    m_rateCorrectionDeltaRad = 0.0;
                }
                else if ( m_state == FootFilterState::Normal
                          && std::abs( nextCorr ) <= 1e-5 && std::abs( prevCorr ) <= 1e-5 )
                {
                    m_correctionRateRadPerSec = 0.0;
                }
            }
            return m_correctionRad;
        };

        if ( params.filterMode == 0 )
        {
            double nextCorr = m_correctionRad;
            if ( std::abs( nextCorr ) <= 1e-4 )
            {
                nextCorr = 0.0;
            }
            else if ( dt > 0.0 )
            {
                nextCorr *= std::exp( -dt / 0.12 );
                if ( std::abs( nextCorr ) <= 1e-4 )
                {
                    nextCorr = 0.0;
                }
            }
            // Clear active state so recovery while unlocked resumes smooth blend-out via the
            // residual-correction fallback instead of restarting a fresh PendingLift timeout.
            m_state = FootFilterState::Normal;
            return finish( nextCorr );
        }

        const double relDeltaYaw = holdRelativeYaw ? 0.0 : ( footDeltaYawRad - waistDeltaYawRad );
        const bool useDamping = ( params.filterMode == 2 || params.filterMode == 3 );
        const bool useLiftGate = ( params.filterMode == 1 || params.filterMode == 3 );
        const double limit = std::isfinite( params.maxCorrectionRad ) && params.maxCorrectionRad > 0.0
                                 ? std::clamp( params.maxCorrectionRad, k_halfTurnRad / 18.0, k_halfTurnRad )
                                 : k_defaultCorrectionLimitRad;
        // When the user lowers the limit mid-lock, release any excess at
        // 90 deg/s rather than snapping the planted foot in one sample.
        const double maxCorr = std::max( limit, std::abs( prevCorr ) - dt * k_halfTurnRad / 2.0 );
        const bool closing = prevCorr * relDeltaYaw > 0.0;
        // Sub-degree/s tracker drift must not keep the release timer paused forever.
        constexpr double driftRateRad = 0.01745329252;
        m_returning = closing && std::abs( relDeltaYaw ) > driftRateRad * dt;

        // Keep the original waist-relative heading separate from the visible
        // correction. Damping and the configured limit can put the virtual foot
        // between the tracker and that heading. Once the tracker catches it,
        // pass the remaining return through rather than build an opposite offset.
        if ( !isActivelyStabilizing() || holdRelativeYaw )
        {
            m_lockGapRad = prevCorr;
        }
        auto lockedCorrection = [&]() {
            m_lockGapRad = std::clamp( m_lockGapRad - relDeltaYaw, -k_halfTurnRad, k_halfTurnRad );
            return std::clamp( prevCorr - relDeltaYaw,
                               std::min( 0.0, m_lockGapRad ),
                               std::max( 0.0, m_lockGapRad ) );
        };

        if ( lockRequested )
        {
            m_state = FootFilterState::ActiveLock;
            m_pendingElapsed = 0.0;

            double nextCorr = lockedCorrection();
            if ( useDamping && !m_returning )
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

        // Once unlocked, crossing the virtual heading ends the correction,
        // even if the tracker crosses it in a single sample.
        if ( closing && std::abs( relDeltaYaw ) >= std::abs( prevCorr ) - 1e-12 )
        {
            m_state = FootFilterState::Normal;
            return finish( 0.0 );
        }

        if ( m_state == FootFilterState::ActiveLock )
        {
            if ( std::abs( m_correctionRad ) < 0.008 && !closing )
            {
                m_state = FootFilterState::Normal;
                return finish( 0.0 );
            }

            if ( useLiftGate && !lifted )
            {
                m_state = FootFilterState::PendingLift;
                m_pendingElapsed = 0.0;
            }
            else
            {
                startBlend( FootFilterState::AirBlend, 0.22 );
            }
        }

        if ( m_state == FootFilterState::PendingLift )
        {
            m_pendingElapsed += dt;
            const double nextCorr = std::clamp( lockedCorrection(), -maxCorr, maxCorr );

            if ( lifted )
            {
                startBlend( FootFilterState::AirBlend, 0.22 );
            }
            else if ( m_pendingElapsed >= std::clamp( params.stopTimeoutSeconds, 0.3, 5.0 ) )
            {
                const double dur = std::clamp( std::abs( nextCorr ) / 0.7854, 0.75, 1.8 );
                startBlend( FootFilterState::TimeoutBlend, dur );
            }
            return finish( nextCorr );
        }

        // Recovery from a temporary Off state also uses the same return rule.
        if ( !isBlending() && std::abs( prevCorr ) > 1e-4 )
        {
            const bool air = lifted || !useLiftGate;
            const double dur = air ? 0.22 : std::clamp( std::abs( prevCorr ) / 0.7854, 0.25, 1.2 );
            startBlend( air ? FootFilterState::AirBlend : FootFilterState::TimeoutBlend, dur );
        }

        if ( isBlending() )
        {
            if ( m_state == FootFilterState::TimeoutBlend && lifted )
            {
                startBlend( FootFilterState::AirBlend, 0.20 );
            }

            // A physical return replaces timed release for this sample. Never
            // restore an already consumed correction on the next idle sample.
            const double residual = closing ? prevCorr - relDeltaYaw : prevCorr;
            if ( m_returning )
            {
                return finish( residual );
            }

            if ( !useLiftGate )
            {
                double nextCorr = residual;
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

            // Apply only the remaining fraction of smoothstep to the current
            // correction, which may have decreased since the last blend step.
            auto remaining = []( double t ) {
                return ( 1.0 - t ) * ( 1.0 - t ) * ( 1.0 + 2.0 * t );
            };
            const double before = remaining( m_blendElapsed / m_blendDuration );
            m_blendElapsed += dt;
            if ( m_blendElapsed >= m_blendDuration || before <= 0.0 )
            {
                m_state = FootFilterState::Normal;
                return finish( 0.0 );
            }
            return finish( residual * remaining( m_blendElapsed / m_blendDuration ) / before );
        }

        m_state = FootFilterState::Normal;
        return finish( 0.0 );
    }

    FootFilterState state() const { return m_state; }
    double correctionRad() const { return m_correctionRad; }
    double correctionRateRadPerSec() const { return m_correctionRateRadPerSec; }
    double footYawRateRadPerSec() const { return m_footYawRateRadPerSec; }
    bool isLifted() const { return m_lift.isLifted(); }
    bool isReturning() const { return m_returning; }
    bool isActivelyStabilizing() const
    {
        return m_state == FootFilterState::ActiveLock
               || m_state == FootFilterState::PendingLift;
    }
    bool isBlending() const
    {
        return m_state == FootFilterState::AirBlend
               || m_state == FootFilterState::TimeoutBlend;
    }

private:
    void resetYawRates()
    {
        m_footYawRateRadPerSec = 0.0;
        m_correctionRateRadPerSec = 0.0;
        m_rateElapsedSec = 0.0;
        m_rateFootDeltaRad = 0.0;
        m_rateCorrectionDeltaRad = 0.0;
    }

    void startBlend( FootFilterState targetState, double durationSec )
    {
        m_state = targetState;
        m_blendElapsed = 0.0;
        m_blendDuration = std::max( 0.05, durationSec );
    }

    FootFilterState m_state = FootFilterState::Normal;
    double m_correctionRad = 0.0;
    double m_correctionRateRadPerSec = 0.0;
    double m_lockGapRad = 0.0;
    bool m_returning = false;
    double m_blendElapsed = 0.0;
    double m_blendDuration = 0.22;
    double m_pendingElapsed = 0.0;
    bool m_hasPrevFoot = false;
    double m_footYawRateRadPerSec = 0.0;
    double m_rateElapsedSec = 0.0;
    double m_rateFootDeltaRad = 0.0;
    double m_rateCorrectionDeltaRad = 0.0;
    Quat m_prevFootWorld{};
    FootLiftDetector m_lift;
};

// Each device has its own clock estimate. Keep receipt time for liveness and
// release timers. Only use relative pose timestamps for kinematics.
class PoseSampleClock
{
public:
    struct Sample
    {
        double time;
        double interval;
        bool discontinuity;
    };

    Sample update( double receipt, double offset, double gapSec )
    {
        // A zero offset is also what drivers without timestamps supply.
        const bool usable = std::isfinite( offset ) && offset >= -0.060 && offset <= 0.0;
        const double raw = receipt + ( usable ? offset : 0.0 );
        const double delta = raw - m_raw;
        const double elapsed = receipt - m_receipt;
        const bool reset = !m_ready || elapsed < 0.0 || elapsed >= gapSec
                           || delta < -0.0001 || delta >= gapSec || usable != m_usable;
        if ( reset )
        {
            m_period = 0.0;
            m_phase = 0.0;
        }
        else if ( delta > 0.0001 )
        {
            // A wireless minimum-latency window expiring can advance the device
            // clock without advancing the IMU by a whole extra sample. Ease only
            // that excess over subsequent samples. Leave normal bursts alone.
            const double step = delta - m_period;
            const double shift = delta - elapsed;
            if ( m_period > 0.0 && step > 0.002 && shift > 0.002
                 && step <= 0.008 && std::abs( elapsed - m_period ) < 0.001 )
            {
                m_phase = std::min( 0.008, m_phase + step );
            }
            else if ( m_period == 0.0 || std::abs( step ) < 0.5 * m_period )
            {
                m_period = m_period == 0.0 ? delta : m_period + 0.1 * step;
            }
            m_phase *= std::exp( -delta / 0.120 );
        }
        const double time = reset ? raw : std::max( m_time, raw - m_phase );
        const double interval = reset ? std::max( 0.0, elapsed ) : time - m_time;
        m_ready = true;
        m_usable = usable;
        m_receipt = receipt;
        m_raw = raw;
        m_time = time;
        return { time, interval, reset };
    }

private:
    bool m_ready = false;
    bool m_usable = false;
    double m_receipt = 0.0;
    double m_raw = 0.0;
    double m_time = 0.0;
    double m_period = 0.0;
    double m_phase = 0.0;
};

// Pure-math coordinator shared by driver_stablest_ankle.cpp and unit tests.
// Handles waist liveness/disconnection/reconnection, device index changes, per-foot stabilization,
// and predicts stabilized foot yaw from the same pose samples the filter uses.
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
    static constexpr double k_maxWaistExtrapSec = 0.06;
    static constexpr double k_waistStaleSec = 0.25;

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
        ( isLeft ? m_leftClock : m_rightClock ) = {};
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

    void onWaistPose( Quat waistWorldQuat, Vec3 upRaw, double nowSec, bool poseValid,
                      double poseTimeOffset = 0.0 )
    {
        if ( !poseValid )
        {
            invalidateWaist();
            return;
        }
        waistWorldQuat = normalizeQuat( waistWorldQuat );
        const auto sample = m_waistClock.update( nowSec, poseTimeOffset, k_maxWaistExtrapSec );
        if ( m_hasValidWaist && !sample.discontinuity
             && nowSec - m_lastWaistTimeSec < k_maxWaistExtrapSec
             && sample.time - m_lastWaistSampleSec < k_maxWaistExtrapSec )
        {
            const double dtW = sample.time - m_lastWaistSampleSec;
            if ( dtW > 1e-4 )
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
                    recordWaistSample( sample.time );
                    return;
                }
            }
            else
            {
                // A repeat is not a new measurement or a fresh tracking heartbeat.
                return;
            }
        }

        // First valid waist sample of a new epoch
        ++m_waistEpoch;
        m_waistYawMeas = 0.0;
        m_waistYawVel = 0.0;
        m_waistSampleCount = 1;
        recordWaistSample( sample.time );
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

    bool isWaistFresh( int32_t waistDeviceIndex, double nowSec ) const
    {
        return waistDeviceIndex >= 0
               && m_hasValidWaist
               && ( nowSec - m_lastWaistTimeSec ) < k_maxWaistExtrapSec;
    }

    double sampleWaistYaw( double sampleSec ) const
    {
        if ( !m_hasValidWaist )
        {
            return 0.0;
        }
        // Foot packets can arrive after a newer waist packet. Interpolate
        // unwrapped yaw within this epoch, never across a tracking outage.
        if ( sampleSec < m_lastWaistSampleSec )
        {
            const auto count = std::min<size_t>( m_waistSampleCount, m_history.size() );
            auto newer = m_history[( m_waistSampleCount - 1 ) % m_history.size()];
            for ( size_t i = 2; i <= count; ++i )
            {
                const auto older = m_history[( m_waistSampleCount - i ) % m_history.size()];
                if ( older.time <= sampleSec )
                {
                    const double u = ( sampleSec - older.time ) / ( newer.time - older.time );
                    return older.yaw + ( newer.yaw - older.yaw ) * u;
                }
                newer = older;
            }
            return newer.yaw;
        }
        const double extrapDt
            = std::clamp( sampleSec - m_lastWaistSampleSec, 0.0, k_maxWaistExtrapSec );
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
                                    Vec3 rawAngAcc,
                                    double poseTimeOffset = 0.0 )
    {
        FootPoseResult res;
        res.outDriverRotation = qRot;
        res.outAngularVelocity = rawAngVel;
        res.outAngularAcceleration = rawAngAcc;

        const bool overlayAlive
            = m_hasOverlayHeartbeat && ( nowSec - m_lastOverlayHeartbeatTimeSec ) < k_overlayStaleSec;
        const bool waistAlive = isWaistAlive( snap.waistDeviceIndex, nowSec );
        const auto sample = ( isLeft ? m_leftClock : m_rightClock ).update(
            nowSec, poseTimeOffset, SingleFootYawStabilizer::k_maxSampleIntervalSec );
        const bool waistFresh = isWaistFresh( snap.waistDeviceIndex, nowSec )
                                && sample.time - m_lastWaistSampleSec < k_maxWaistExtrapSec;
        const bool waistHoldingGap = waistAlive && !waistFresh;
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
        params.maxCorrectionRad = snap.maxCorrectionRad;

        SingleFootYawStabilizer& stab = isLeft ? m_leftStab : m_rightStab;
        bool& hasTime = isLeft ? m_hasLeftTime : m_hasRightTime;
        double& lastTime = isLeft ? m_lastLeftTimeSec : m_lastRightTimeSec;
        uint64_t& footWaistEpoch = isLeft ? m_leftWaistEpoch : m_rightWaistEpoch;
        double& footLastWaistYaw = isLeft ? m_leftLastWaistYaw : m_rightLastWaistYaw;

        const double elapsed = nowSec - lastTime;
        const bool footFirstOrClockReset = !hasTime || elapsed < 0.0;
        const bool footHadGap = hasTime && elapsed >= SingleFootYawStabilizer::k_maxSampleIntervalSec;
        if ( footFirstOrClockReset
             || ( footHadGap && std::abs( stab.correctionRad() ) <= 1e-5 ) )
        {
            stab.reset();
            lastTime = nowSec;
            hasTime = true;
            if ( waistFresh )
            {
                footLastWaistYaw = sampleWaistYaw( sample.time );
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

        const bool rebase = footHadGap || sample.discontinuity;
        const bool rawLockReq = isLeft ? ( snap.lockLeft != 0 ) : ( snap.lockRight != 0 );
        const bool lockReq = overlayAlive && waistAlive && rawLockReq;
        const double wallDt = std::clamp( elapsed, 0.0, SingleFootYawStabilizer::k_maxSampleIntervalSec );
        const double poseDt = rebase || !waistFresh ? wallDt : sample.interval;
        const double dt = lockReq && params.filterMode != 0 ? poseDt : wallDt;
        lastTime = nowSec;

        double waistDelta = 0.0;
        bool waistReferenceChanged = false;
        if ( rebase )
        {
            // Keep existing correction continuity across a foot sample gap instead of snapping to 0,
            // while letting stab.update() advance decay/release timers and suppress raw yaw spikes.
            stab.rebaseFootYaw( qWorld );
            if ( waistFresh )
            {
                footLastWaistYaw = sampleWaistYaw( sample.time );
                footWaistEpoch = m_waistEpoch;
            }
            else
            {
                footWaistEpoch = 0;
                footLastWaistYaw = 0.0;
            }
        }
        else if ( waistFresh )
        {
            waistReferenceChanged = ( footWaistEpoch != m_waistEpoch );
            const double currWaistYaw = sampleWaistYaw( sample.time );
            if ( !waistReferenceChanged )
            {
                waistDelta = currWaistYaw - footLastWaistYaw;
            }
            else
            {
                // Discard relative motion across the missing waist reference without zeroing foot yaw rate.
                footWaistEpoch = m_waistEpoch;
            }
            footLastWaistYaw = currWaistYaw;
        }
        else
        {
            // Both brief waist gap (0.06..0.25s) and full waist outage force a clean rebase on next fresh waist sample.
            footWaistEpoch = 0;
        }

        const bool holdRelativeYaw = rebase || waistHoldingGap || waistReferenceChanged;

        const double corrRad = stab.update(
            qWorld, footHeight, waistDelta, dt, lockReq, params, upRaw, holdRelativeYaw, poseDt );
        const double corrRate = stab.correctionRateRadPerSec();
        const bool stabilizing = stab.isActivelyStabilizing() || stab.isReturning();

        res.correctionRad = corrRad;
        res.correctionRateRadPerSec = corrRate;
        res.state = stab.state();
        res.lifted = stab.isLifted();

        if ( !stabilizing && std::abs( corrRad ) <= 1e-5 && std::abs( corrRate ) <= 1e-4 )
        {
            res.modified = false;
            return res;
        }

        const Vec3 upDriver = normalizeVec( rotateVec( conjugateQuat( qWfd ), upRaw ) );
        const Quat qCorr = fromAxisAngle( upDriver, corrRad );
        res.outDriverRotation = normalizeQuat( multiplyQuat( qCorr, qRot ) );

        // Use the sampled yaw rate whenever the stabilizer is actively modifying pose
        // (including final blend/decay frames where corrRate != 0). The driver's IMU rate
        // can come from a different instant and reintroduce filtered-out motion.
        // OpenHouse reports angular vectors in the IMU frame. Project on the
        // same physical up axis in that frame, without rotating the swing.
        const Vec3 rateAxis = snap.driverMode == AnkleDriverMode::OpenHouse
                                  ? normalizeVec( rotateVec( conjugateQuat( qRot ), upDriver ) )
                                  : upDriver;
        const double rawYawVel = dotVec( rawAngVel, rateAxis );
        const double baseYawVel = stab.footYawRateRadPerSec();
        const double predictionDelta = ( baseYawVel - rawYawVel ) + corrRate;
        res.outAngularVelocity = {
            rawAngVel.x + rateAxis.x * predictionDelta,
            rawAngVel.y + rateAxis.y * predictionDelta,
            rawAngVel.z + rateAxis.z * predictionDelta,
        };

        // Scale down only the vertical angular acceleration component when actively opposing raw yaw motion
        // so prediction does not overshoot; pitch/roll angular acceleration remains untouched.
        if ( stabilizing )
        {
            const double outYawVel = baseYawVel + corrRate;
            double accKeepRatio = 1.0;
            if ( std::abs( rawYawVel ) > 0.05 )
            {
                accKeepRatio = std::clamp( outYawVel / rawYawVel, 0.0, 1.0 );
            }
            else if ( std::abs( corrRate ) > 0.05 )
            {
                accKeepRatio = 0.0;
            }
            const double aaYaw = dotVec( rawAngAcc, rateAxis );
            const double deltaAa = aaYaw * ( accKeepRatio - 1.0 );
            res.outAngularAcceleration = {
                rawAngAcc.x + rateAxis.x * deltaAa,
                rawAngAcc.y + rateAxis.y * deltaAa,
                rawAngAcc.z + rateAxis.z * deltaAa,
            };
        }

        res.modified = true;
        return res;
    }

private:
    struct WaistSample
    {
        double time;
        double yaw;
    };

    void recordWaistSample( double time )
    {
        m_lastWaistSampleSec = time;
        m_history[( m_waistSampleCount - 1 ) % m_history.size()] = { time, m_waistYawMeas };
    }

    void invalidateWaist()
    {
        m_hasValidWaist = false;
        m_waistClock = {};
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
    PoseSampleClock m_waistClock, m_leftClock, m_rightClock;
    std::array<WaistSample, 64> m_history{};
    double m_lastWaistSampleSec = 0.0;
    Quat m_prevWaistWorld{};
    double m_lastWaistTimeSec = 0.0;
    double m_waistYawMeas = 0.0;
    double m_waistYawVel = 0.0;
    uint64_t m_waistSampleCount = 0;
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
