#pragma once
// Safety supervisor for a cabin-crew robot.
//
// A planner (any AI, including an AGI) only ever PROPOSES motion. This small, deterministic
// layer decides what is allowed. It has no connection to the aircraft's flight controls.
#include <memory>
#include <string>
#include "../HAL.h"

namespace aircrew {

enum class FlightPhase { Parked, Taxi, Takeoff, Climb, Cruise, Descent, Landing, Evacuation };
enum class State { Stowed, Working, Stowing, SafeStop, Isolated };

struct Inputs {                        // refreshed every cycle
    double now_s = 0;                  // monotonic clock
    double link_time_s = 0;            // time of the last valid aircraft data message
    FlightPhase phase = FlightPhase::Parked;
    bool seatbelt_sign = false;
    double vertical_g = 1.0;
    bool crew_stop = false;            // stop button or voice command from any human crew member
    bool crew_reset = false;           // deliberate human reset after a stop
    bool in_dock = true;
    bool dock_locked = false;
    double battery_c = 25;
    double person_distance_m = 10;
    double contact_force_n = 0;
    bool sensors_ok = true;
};

struct Proposal { double speed_m_s = 0; double force_n = 0; bool carrying_hot_item = false; };

struct Command {
    State state = State::Stowed;
    double max_speed_m_s = 0;
    double max_force_n = 0;
    bool return_to_dock = false;
    bool lock_dock = true;
    bool motors_enabled = false;
    bool alert_crew = false;
    std::string reason;
};

struct Limits {                        // placeholders: set from a hazard analysis and test
    double speed_clear = 0.8, speed_near = 0.25, near_m = 1.0;
    double force_clear = 80, force_near = 40, contact_trip_n = 65;
    double battery_warn_c = 50, battery_trip_c = 60;
    double link_timeout_s = 1.0, g_band = 0.25;
};

class CabinSupervisor {
public:
    explicit CabinSupervisor(Limits l = {}) : lim_(l) {}
    Command step(const Inputs& in, const Proposal& p);
    State state() const { return state_; }
private:
    Limits lim_;
    State state_ = State::Stowed;
    std::string latched_;
};

// Anything that chooses tasks implements this. It never touches the motors directly.
class ITaskPlanner {
public:
    virtual ~ITaskPlanner() = default;
    virtual Proposal propose(const Inputs& in) = 0;
};

const char* name(State s);
}
