#include "../../src/utils/StableTurn.h"
#include <cassert>

using advsettings::StableTurn;
using advsettings::StableTurnButton;
using namespace std::chrono;

static StableTurn::Clock::time_point at( int microsecondsSinceStart )
{
    return StableTurn::Clock::time_point{} + microseconds( microsecondsSinceStart );
}

int main()
{
    const StableTurnButton up{ false, 0.0 };
    const StableTurnButton down{ true, 0.0 };
    for ( int hz : { 30, 45, 72, 90, 120, 144 } )
    {
        StableTurn hold, click, slow;
        int heldAngle = 0, clickAngle = 0, slowAngle = 0;
        for ( int tick = 0; tick <= hz; ++tick )
        {
            const auto now = at( tick * 1000000 / hz );
            heldAngle += hold.update( now, up, tick < hz ? down : up, 90, false, 1 );
            clickAngle += click.update( now, tick == 0 ? down : up, up, 90, true, 0.375 );
            slowAngle += slow.update( now, up, down, 0.3, false, 1 );
        }
        assert( heldAngle == 9000 );
        assert( clickAngle == -3375 );
        assert( slowAngle == 30 );
    }

    // A press at 0.02s and release at 0.08s, both reported by later polls.
    StableTurn hold;
    hold.update( at( 0 ), up, up, 100, false, 1 );
    assert( hold.update( at( 50000 ), up, { true, 0.03 }, 100, false, 1 ) == 300 );
    assert( hold.update( at( 200000 ), up, { false, 0.12 }, 100, false, 1 ) == 300 );
    assert( hold.update( at( 800000 ), up, up, 100, false, 1 ) == 0 );

    // Same sampled window: right releases at 0.3s, left presses at 0.4s.
    StableTurn reverse;
    reverse.update( at( 0 ), up, down, 100, false, 1 );
    assert( reverse.update( at( 500000 ), { true, 0.1 }, { false, 0.2 },
                            100, false, 1 ) == 2000 );

    // Irregular ticks, including a stall, must cover the same physical second.
    StableTurn uneven;
    int total = 0;
    for ( int us : { 0, 3400, 17000, 22800, 798123, 999987, 1000000 } )
    {
        total += uneven.update( at( us ), down, up, 73.27, false, 1 );
    }
    assert( total == -7327 );
    uneven.update( at( 1000000 ), down, down, 73.27, false, 1 );
    assert( uneven.update( at( 1500000 ), down, down, 73.27, false, 1 ) == 0 );

    // A single late tick crosses the deadline; holding never restarts it.
    StableTurn click;
    click.update( at( 0 ), down, up, 90, true, 0.5 );
    assert( click.update( at( 1800000 ), down, up, 90, true, 0.5 ) == -4500 );
    assert( click.update( at( 1900000 ), down, up, 90, true, 0.5 ) == 0 );
    click.update( at( 2000000 ), up, down, 90, true, 0.5 );
    assert( click.update( at( 2200000 ), down, down, 90, true, 0.5 ) == 1800 );
    assert( click.update( at( 3000000 ), up, up, 90, true, 0.5 ) == -4500 );

    click.update( at( 4000000 ), down, up, 90, true, 10 );
    click.cancel();
    assert( click.update( at( 8000000 ), down, up, 90, true, 10 ) == 0 );
    assert( click.update( at( 9000000 ), down, up, 90, true, 10 ) == 0 );

    // Reset after the user released the button, while OneClick is still turning.
    StableTurn timed;
    timed.update( at( 0 ), up, down, 90, true, 1 );
    assert( timed.update( at( 100000 ), up, up, 90, true, 1 ) == 900 );
    timed.cancel();
    assert( timed.update( at( 100000 ), up, up, 90, true, 1 ) == 0 );
    assert( timed.update( at( 200000 ), up, up, 90, true, 1 ) == 0 );
    timed.update( at( 300000 ), up, down, 90, true, 1 );
    assert( timed.update( at( 1500000 ), up, up, 90, true, 1 ) == 9000 );

    // Hold right while a single click starts a timed left turn.
    StableTurn held, oneClick;
    held.update( at( 0 ), up, down, 90, false, 0 );
    oneClick.update( at( 0 ), down, up, 90, true, 0.5 );
    assert( held.update( at( 250000 ), up, up, 90, false, 0 ) == 2250 );
    assert( oneClick.update( at( 250000 ), up, up, 90, true, 0.5 ) == -2250 );
    assert( held.update( at( 500000 ), up, down, 90, false, 0 ) == 0 );
    assert( oneClick.update( at( 500000 ), up, up, 90, true, 0.5 ) == -2250 );
    assert( held.update( at( 750000 ), up, down, 90, false, 0 ) == 2250 );
    assert( oneClick.update( at( 750000 ), up, up, 90, true, 0.5 ) == 0 );

    // Hold at 30 degrees/s while a separate click targets 75 degrees in 0.5s.
    // Updated click settings apply only to the next press.
    for ( int hz : { 30, 45, 90, 144 } )
    {
        StableTurn heldTurn, timedTurn;
        int heldAngle = 0, clickedAngle = 0;
        for ( int tick = 0; tick <= hz; ++tick )
        {
            auto now = at( tick * 1000000 / hz );
            heldAngle += heldTurn.update( now, up, down, 30, false, 0 );
            const double clickRate = tick == 0 ? 75.0 / 0.5 : 30.0 / 2.0;
            clickedAngle += timedTurn.update(
                now, up, tick == 0 ? down : up, clickRate, true, tick == 0 ? 0.5 : 2.0 );
        }
        assert( heldAngle == 3000 );
        assert( clickedAngle == 7500 );
        timedTurn.update( at( 1100000 ), down, up, 30.0 / 2.0, true, 2.0 );
        assert( timedTurn.update( at( 3100000 ), up, up, 1, true, 5.0 ) == -3000 );
    }
}
