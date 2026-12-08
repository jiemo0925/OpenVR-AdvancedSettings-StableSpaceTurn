#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>

namespace advsettings
{
struct StableTurnButton
{
    bool down;
    double secondsSinceChange;
};

class StableTurn
{
public:
    using Clock = std::chrono::steady_clock;

    void cancel()
    {
        m_direction = 0;
        m_remainingSeconds = 0.0;
        m_oneClickRate = 0.0;
        m_fraction = 0.0;
        m_previousUpdate.reset();
    }

    // Return the signed rotation increment in hundredths of a degree.
    int update( Clock::time_point now, StableTurnButton left,
                StableTurnButton right, double degreesPerSecond,
                bool oneClick, double durationSeconds )
    {
        const double elapsed = std::chrono::duration<double>(
            now - m_previousUpdate.value_or( now ) ).count();
        m_previousUpdate = now;

        // An input edge can fall between updates. Split the elapsed interval
        // at each edge, applying both together if they share a timestamp.
        const auto edgeTime = [elapsed]( StableTurnButton button, bool wasDown ) {
            if ( button.down == wasDown || !std::isfinite( button.secondsSinceChange ) )
            {
                return elapsed;
            }
            return elapsed - std::clamp( button.secondsSinceChange, 0.0, elapsed );
        };
        const double leftAt = edgeTime( left, m_leftDown );
        const double rightAt = edgeTime( right, m_rightDown );
        double cursor = 0.0;
        double degrees = 0.0;
        for ( double at : { ( std::min )( leftAt, rightAt ),
                            ( std::max )( leftAt, rightAt ) } )
        {
            degrees += advance( at - cursor, degreesPerSecond, oneClick );
            cursor = at;
            setButtons( leftAt <= at ? left.down : m_leftDown,
                        rightAt <= at ? right.down : m_rightDown,
                        degreesPerSecond, oneClick, durationSeconds );
        }
        degrees += advance( elapsed - cursor, degreesPerSecond, oneClick );
        if ( degrees == 0.0 )
        {
            return 0;
        }

        // Reduce complete revolutions before converting to integer units.
        // Carry the rounding error so slow motion survives high update rates.
        const double exact = std::fmod( degrees, 360.0 ) * 100.0 + m_fraction;
        const int whole = static_cast<int>( std::round( exact ) );
        m_fraction = exact - whole;
        return whole;
    }

private:
    double advance( double seconds, double rate, bool oneClick )
    {
        if ( oneClick )
        {
            seconds = ( std::min )( seconds, m_remainingSeconds );
            m_remainingSeconds -= seconds;
            rate = m_oneClickRate;
        }
        return rate > 0.0 && std::isfinite( rate )
                   ? m_direction * std::fmod( seconds, 360.0 / rate ) * rate
                   : 0.0;
    }

    void setButtons( bool left, bool right, double rate, bool oneClick, double duration )
    {
        if ( left == m_leftDown && right == m_rightDown )
        {
            return;
        }
        if ( oneClick )
        {
            const bool startLeft = left && !m_leftDown;
            const bool startRight = right && !m_rightDown;
            if ( startLeft || startRight )
            {
                m_direction = int( startRight ) - int( startLeft );
                m_remainingSeconds = duration;
                m_oneClickRate = rate;
            }
        }
        else
        {
            m_direction = int( right ) - int( left );
        }
        m_leftDown = left;
        m_rightDown = right;
    }

    std::optional<Clock::time_point> m_previousUpdate;
    bool m_leftDown = false;
    bool m_rightDown = false;
    int m_direction = 0;
    double m_remainingSeconds = 0.0;
    double m_oneClickRate = 0.0;
    double m_fraction = 0.0;
};
} // namespace advsettings
