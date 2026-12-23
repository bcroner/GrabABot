#include "CabinSupervisor.h"
#include <algorithm>
#include <cmath>

namespace aircrew {

const char* name(State s) {
    switch (s) {
        case State::Stowed: return "Stowed"; case State::Working: return "Working"; case State::Stowing: return "Stowing";
        case State::SafeStop: return "SafeStop"; case State::Isolated: return "Isolated";
    }
    return "?";
}

static bool finite(const Inputs& i) {
    return std::isfinite(i.now_s) && std::isfinite(i.link_time_s) && std::isfinite(i.vertical_g) && std::isfinite(i.battery_c) &&
           std::isfinite(i.person_distance_m) && std::isfinite(i.contact_force_n);
}

Command CabinSupervisor::step(const Inputs& in, const Proposal& p) {
    Command c;
    const bool bad = !in.sensors_ok || !finite(in);

    // 1. Battery overheating outranks everything and cannot be reset in flight.
    if (state_ == State::Isolated || (std::isfinite(in.battery_c) && in.battery_c >= lim_.battery_trip_c)) {
        state_ = State::Isolated;
        c.state = state_; c.alert_crew = true; c.lock_dock = in.in_dock; c.reason = "battery overheating: motors off, battery disconnected";
        return c;
    }
    // 2. Latched stops. Motion stops where it is, brakes on. Only a human reset clears it.
    const bool link_lost = in.now_s - in.link_time_s > lim_.link_timeout_s || in.link_time_s > in.now_s;
    const bool home = in.in_dock && in.dock_locked;
    if (in.crew_stop) latched_ = "stopped by crew";
    else if (bad) latched_ = "sensor fault";
    else if (std::fabs(in.contact_force_n) > lim_.contact_trip_n) latched_ = "contact force too high";
    else if (link_lost && !home) latched_ = "aircraft data lost";
    else if (in.crew_reset) latched_.clear();
    if (!latched_.empty()) {
        state_ = State::SafeStop;
        c.state = state_; c.alert_crew = true; c.lock_dock = in.in_dock; c.reason = latched_;
        return c;
    }
    // Locked in the dock without data: stay put, but no human is needed when the data returns.
    if (link_lost) { state_ = State::Stowed; c.state = state_; c.reason = "waiting for aircraft data"; return c; }
    // 3. Free to work only in smooth cruise or parked. Otherwise go home and lock.
    std::string stow;
    if (in.phase != FlightPhase::Cruise && in.phase != FlightPhase::Parked) stow = in.phase == FlightPhase::Evacuation ? "evacuation: keep aisle and exits clear" : "flight phase";
    else if (in.seatbelt_sign) stow = "seat belt sign";
    else if (std::fabs(in.vertical_g - 1.0) > lim_.g_band) stow = "turbulence";
    else if (in.battery_c >= lim_.battery_warn_c) stow = "battery warm";

    const bool near = in.person_distance_m < lim_.near_m;
    const double vmax = near ? lim_.speed_near : lim_.speed_clear, fmax = near ? lim_.force_near : lim_.force_clear;
    if (!stow.empty()) {
        c.reason = stow;
        if (in.in_dock) { state_ = State::Stowed; c.alert_crew = !in.dock_locked; }
        else if (in.phase == FlightPhase::Evacuation || std::fabs(in.vertical_g - 1.0) > 2 * lim_.g_band) {
            // Too rough, or people need the aisle: hold the nearest fixture rather than travel.
            state_ = State::SafeStop; c.lock_dock = false; c.alert_crew = true; c.reason += ": clamped in place";
        } else {
            state_ = State::Stowing; c.return_to_dock = c.motors_enabled = true; c.lock_dock = false; c.max_speed_m_s = vmax; c.max_force_n = fmax;
        }
        c.state = state_; return c;
    }
    // 4. Working. The planner's proposal is clamped, never trusted.
    state_ = State::Working;
    auto clamp = [](double v, double hi) { return std::isfinite(v) ? std::clamp(v, 0.0, hi) : 0.0; };
    c.max_speed_m_s = clamp(p.speed_m_s, p.carrying_hot_item ? lim_.speed_near : vmax);
    c.max_force_n = clamp(p.force_n, fmax);
    c.state = state_; c.motors_enabled = true; c.lock_dock = false; c.reason = "working";
    return c;
}
}
