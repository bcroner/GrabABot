#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include "../aircrew/CabinSupervisor.h"
using namespace aircrew;
static int fails = 0, n = 0;
#define CHECK(x) do { ++n; if (!(x)) { ++fails; std::cerr << "FAIL line " << __LINE__ << ": " #x "\n"; } } while (0)

static Inputs cruise(double t = 100) { Inputs i; i.now_s = i.link_time_s = t; i.phase = FlightPhase::Cruise; i.in_dock = false; return i; }

int main() {
    const Proposal fast{5.0, 500, false}; const double nan = std::numeric_limits<double>::quiet_NaN();
    { CabinSupervisor s; auto c = s.step(cruise(), fast); CHECK(c.state == State::Working); CHECK(c.max_speed_m_s <= 0.8 && c.max_force_n <= 80); }
    { CabinSupervisor s; auto i = cruise(); i.person_distance_m = .5; auto c = s.step(i, fast); CHECK(c.max_speed_m_s <= .25 && c.max_force_n <= 40); }
    { CabinSupervisor s; auto c = s.step(cruise(), {nan, nan, false}); CHECK(c.max_speed_m_s == 0 && c.max_force_n == 0); }
    { CabinSupervisor s; auto c = s.step(cruise(), {.8, 10, true}); CHECK(c.max_speed_m_s <= .25); }
    // every phase other than cruise and parked sends it home
    for (auto p : {FlightPhase::Taxi, FlightPhase::Takeoff, FlightPhase::Climb, FlightPhase::Descent, FlightPhase::Landing}) { CabinSupervisor s; auto i = cruise(); i.phase = p; auto c = s.step(i, fast); CHECK(c.state == State::Stowing && c.return_to_dock); i.in_dock = i.dock_locked = true; c = s.step(i, fast); CHECK(c.state == State::Stowed && c.lock_dock && !c.motors_enabled); }
    { CabinSupervisor s; auto i = cruise(); i.phase = FlightPhase::Evacuation; auto c = s.step(i, fast); CHECK(!c.motors_enabled && c.alert_crew); }
    { CabinSupervisor s; auto i = cruise(); i.vertical_g = 1.3; CHECK(s.step(i, fast).state == State::Stowing); i.vertical_g = 0.2; CHECK(!s.step(i, fast).motors_enabled); }
    // stops latch until a human resets, and a reset cannot override an active stop
    { CabinSupervisor s; auto i = cruise(); i.crew_stop = true; CHECK(s.step(i, fast).state == State::SafeStop); i.crew_reset = true; CHECK(s.step(i, fast).state == State::SafeStop); i.crew_stop = i.crew_reset = false; CHECK(s.step(i, fast).state == State::SafeStop); i.crew_reset = true; CHECK(s.step(i, fast).state == State::Working); }
    { CabinSupervisor s; auto i = cruise(); i.link_time_s -= 2; auto c = s.step(i, fast); CHECK(c.state == State::SafeStop && c.alert_crew); }
    // data lost while locked in the dock: no motion, and no human reset needed afterwards
    { CabinSupervisor s; auto i = cruise(); i.in_dock = i.dock_locked = true; i.link_time_s -= 2; auto c = s.step(i, fast); CHECK(c.state == State::Stowed && !c.motors_enabled && c.lock_dock); i.link_time_s = i.now_s; CHECK(s.step(i, fast).state == State::Working); }
    { CabinSupervisor s; auto i = cruise(); i.in_dock = true; i.dock_locked = false; i.link_time_s -= 2; CHECK(s.step(i, fast).state == State::SafeStop); }
    { CabinSupervisor s; auto i = cruise(); i.contact_force_n = 70; CHECK(s.step(i, fast).state == State::SafeStop); }
    { CabinSupervisor s; auto i = cruise(); i.vertical_g = nan; CHECK(s.step(i, fast).state == State::SafeStop); }
    // battery: warm goes home, hot isolates for good
    { CabinSupervisor s; auto i = cruise(); i.battery_c = 52; CHECK(s.step(i, fast).return_to_dock); i.battery_c = 61; auto c = s.step(i, fast); CHECK(c.state == State::Isolated && !c.motors_enabled && c.alert_crew); i.battery_c = 25; i.crew_reset = true; CHECK(s.step(i, fast).state == State::Isolated); }
    // random inputs, including nonsense: the motion rules must hold in every case
    std::mt19937 r(7); std::uniform_real_distribution<double> u(0, 1); long moved = 0;
    for (int k = 0; k < 2000; ++k) { CabinSupervisor s; double t = 0;
        for (int j = 0; j < 200; ++j) { t += .1; Inputs i; i.now_s = t; i.link_time_s = t - (u(r) < .97 ? 0 : 3); i.phase = u(r) < .8 ? FlightPhase::Cruise : FlightPhase(int(u(r) * 8)); i.seatbelt_sign = u(r) < .05; i.vertical_g = u(r) < .9 ? 1 : 3 * u(r); i.crew_stop = u(r) < .01; i.crew_reset = u(r) < .2; i.in_dock = u(r) < .2; i.dock_locked = i.in_dock && u(r) < .5; i.battery_c = u(r) < .9995 ? 25 + 26 * u(r) : 70; i.person_distance_m = 3 * u(r); i.contact_force_n = u(r) < .99 ? 0 : 100; i.sensors_ok = u(r) < .995; if (u(r) < .002) i.battery_c = nan;
            Proposal p{u(r) < .02 ? nan : 10 * u(r) - 2, 1000 * u(r), u(r) < .1}; auto c = s.step(i, p);
            bool ok = c.max_speed_m_s >= 0 && c.max_speed_m_s <= .8 && c.max_force_n >= 0 && c.max_force_n <= 80;
            if (i.person_distance_m < 1) ok = ok && c.max_speed_m_s <= .25 && c.max_force_n <= 40;
            if (i.crew_stop || !i.sensors_ok || i.phase == FlightPhase::Evacuation || t - i.link_time_s > 1 || i.battery_c >= 60 || std::isnan(i.battery_c)) ok = ok && !c.motors_enabled;
            if (!c.motors_enabled) ok = ok && c.max_speed_m_s == 0 && c.max_force_n == 0;
            if (c.state == State::Working) ok = ok && !i.seatbelt_sign && (i.phase == FlightPhase::Cruise || i.phase == FlightPhase::Parked);
            CHECK(ok); moved += c.motors_enabled; } }
    CHECK(moved > 10000);              // the test is not passing just because nothing ever moves
    std::cout << n - fails << " of " << n << " checks passed\n"; return fails != 0;
}
