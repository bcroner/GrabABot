// Plain C interface to CabinSupervisor, so Python (and ROS 2) use the same tested rules.
#include "CabinSupervisor.h"
#include <cstring>
#include <new>
using namespace aircrew;

extern "C" {
struct GbIn { double now_s, link_time_s, vertical_g, battery_c, person_distance_m, contact_force_n, speed, force; int phase, seatbelt, crew_stop, crew_reset, in_dock, dock_locked, sensors_ok, hot; };
struct GbOut { double max_speed, max_force; int state, return_to_dock, lock_dock, motors, alert; char reason[96]; };

void* gb_new(double speed_clear, double speed_near) { Limits l; l.speed_clear = speed_clear; l.speed_near = speed_near; return new (std::nothrow) CabinSupervisor(l); }
void gb_free(void* p) { delete static_cast<CabinSupervisor*>(p); }
int gb_sizes(int which) { return which ? int(sizeof(GbOut)) : int(sizeof(GbIn)); }

int gb_step(void* p, const GbIn* i, GbOut* o) {
    if (!p || !i || !o) return -1;
    Inputs in; in.now_s = i->now_s; in.link_time_s = i->link_time_s; in.vertical_g = i->vertical_g; in.battery_c = i->battery_c; in.person_distance_m = i->person_distance_m; in.contact_force_n = i->contact_force_n;
    in.seatbelt_sign = i->seatbelt; in.crew_stop = i->crew_stop; in.crew_reset = i->crew_reset; in.in_dock = i->in_dock; in.dock_locked = i->dock_locked; in.sensors_ok = i->sensors_ok;
    if (i->phase < 0 || i->phase > int(FlightPhase::Evacuation)) in.sensors_ok = false; else in.phase = FlightPhase(i->phase);
    Command c = static_cast<CabinSupervisor*>(p)->step(in, {i->speed, i->force, i->hot != 0});
    *o = {}; o->max_speed = c.max_speed_m_s; o->max_force = c.max_force_n; o->state = int(c.state); o->return_to_dock = c.return_to_dock; o->lock_dock = c.lock_dock; o->motors = c.motors_enabled; o->alert = c.alert_crew;
    std::strncpy(o->reason, c.reason.c_str(), sizeof(o->reason) - 1); return 0;
}
}
