// Simulated GrabABot shift on a 44.4-hour BPJ-2H flight, run through the real CabinSupervisor.
//   ./shift [flights]        summary of every configuration as JSON
//   ./shift --trace          one bad-day flight, robot by robot, as CSV
// Service times, demand and power are ASSUMPTIONS (see docs/SHIFT_SIM.md). No robot has been measured.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <iostream>
#include <random>
#include <string>
#include <vector>
#include "../aircrew/CabinSupervisor.h"
using namespace aircrew;

constexpr double FT = 0.3048, HOURS = 44.4, DT = 0.5;
constexpr double GALLEY = 4.85 * FT, LAV[2] = {8.25 * FT, 55 * FT}, REST = 12 * FT, DECK = 0.5 * FT;

struct Config { std::string name; int robots = 2; double dock[2] = {8.25 * FT, 55 * FT}; int tray = 1; double kwh = 2.0; bool bad_day = false; double charge_kw = 1.0; double vmax = 9, docked = .08, waiting = .15, working = .35, moving = .5; };
enum Kind { Meal, Drink, Clear, Lav, Bed, KINDS };
static const char* KN[] = {"meal", "drink", "clear", "lavatory", "bed"};
static const double DEADLINE_MIN[] = {20, 10, 45, 60, 60};
struct Job { Kind k; double x, t; };
struct Leg { double x, work_s; int done; };            // done = index of the job finished by this leg, or -1
struct Robot {
    CabinSupervisor sup; double x = 0, dock = 0, soc = 1, min_soc = 1, busy_s = 0, stow_start = -1, stop_until = -1, fault_t = -1; bool in_dock = true, dead = false, hot = false, blocks = false;
    std::vector<Job> jobs; std::vector<Leg> legs; size_t leg = 0; double work_left = 0, lo = 0, hi = 0; Command c;
    bool active() const { return !in_dock || !legs.empty(); }
};
struct Result { std::vector<double> wait[KINDS]; double busy = 0, aisle = 0, min_soc = 1, max_stow = 0, stowed_calls = 0; double kwh = 0; int resets = 0, unfinished = 0, moved_when_forbidden = 0, collisions = 0, tows = 0; };

static Result fly(const Config& cf, unsigned seed, std::ostream* trace = nullptr) {
    std::mt19937 r(seed); auto U = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(r); };
    auto Ex = [&](double mean) { return std::exponential_distribution<double>(1 / mean)(r); };
    Result R; const double END = HOURS * 3600, CRUISE0 = 0.45 * 3600, CRUISE1 = END - 0.5 * 3600;
    // ---- demand: 12 passengers and 6 pilots
    struct P { double x, sleep0; }; std::vector<P> ps; std::vector<Job> plan;
    for (int i = 0; i < 12; ++i) ps.push_back({(14 + 6.5 * (i / 2) + 3.25) * FT, 13 + U(-1.5, 1.5)});       // flight hour of first sleep
    auto asleep = [&](const P& p, double h) { double a = std::fmod(h - p.sleep0 + 48, 24); return a < 8; };
    for (auto& p : ps) {
        for (int day = 0; day < 3; ++day) for (double m : {1.5, 6.5, 11.5}) { double h = p.sleep0 - 13 + 24 * day + m + U(-.4, .4); if (h > .5 && h < HOURS - 1.5) plan.push_back({Meal, p.x, h * 3600}); }
        for (double h = Ex(2); h < HOURS - .7; h += Ex(2)) if (!asleep(p, h) && h > .5) plan.push_back({Drink, p.x, h * 3600});   // one every 2 h awake
        for (int day = 0; day < 2; ++day) for (double h : {p.sleep0 + 24 * day - .7, p.sleep0 + 24 * day + 8.6}) if (h < HOURS - 1) plan.push_back({Bed, p.x, h * 3600});
    }
    for (int i = 0; i < 6; ++i) for (double h = 1 + i * .9; h < HOURS - 1.5; h += 6.5) { plan.push_back({Meal, i % 3 ? REST : DECK, h * 3600}); }
    for (int l = 0; l < 2; ++l) for (double h = 2 + l; h < HOURS - 1; h += 3) plan.push_back({Lav, LAV[l], h * 3600});
    std::sort(plan.begin(), plan.end(), [](auto& a, auto& b) { return a.t < b.t; });
    // ---- weather and faults
    struct Ev { double a, b, g; }; std::vector<Ev> rough; std::vector<double> drop;
    for (double t = CRUISE0 + Ex(4 * 3600); t < CRUISE1; t += Ex(4 * 3600)) rough.push_back({t, t + 300 + Ex(600), U(1.26, 1.45)});     // light to moderate, about every 4 h
    for (double t = Ex(20 * 3600); t < CRUISE1; t += Ex(20 * 3600)) drop.push_back(t);                                               // data dropout about every 20 h
    if (cf.bad_day) rough.push_back({16 * 3600., 16 * 3600. + 240, 1.8});
    std::vector<Robot> rb(cf.robots); for (int i = 0; i < cf.robots; ++i) rb[i].x = rb[i].dock = cf.dock[i];
    std::deque<Job> q; size_t next = 0; double link_t = 0; long aisle = 0, steps = 0;

    for (double t = 0; t < END; t += DT, ++steps) {
        while (next < plan.size() && plan[next].t <= t) q.push_back(plan[next++]);
        FlightPhase ph = t < 900 ? FlightPhase::Taxi : t < CRUISE0 ? FlightPhase::Climb : t < CRUISE1 ? FlightPhase::Cruise : FlightPhase::Descent;
        double g = 1; bool sign = ph != FlightPhase::Cruise; for (auto& e : rough) if (t >= e.a && t < e.b) { g = e.g; sign = true; }
        bool link = true; for (double d : drop) if (t >= d && t < d + 3) link = false;
        if (link) link_t = t;
        for (size_t i = 0; i < rb.size(); ++i) {
            Robot& b = rb[i]; const Robot* o = rb.size() > 1 ? &rb[1 - i] : nullptr;
            // ---- pick work: earliest deadline whose stretch of aisle nobody else holds
            if (b.legs.empty() && !b.dead && b.c.state != State::SafeStop && ph == FlightPhase::Cruise && !sign && b.soc > .35 && t < CRUISE1 - 900) {
                std::vector<size_t> id(q.size()); for (size_t k = 0; k < id.size(); ++k) id[k] = k;
                std::sort(id.begin(), id.end(), [&](size_t a, size_t c) { return q[a].t + 60 * DEADLINE_MIN[q[a].k] < q[c].t + 60 * DEADLINE_MIN[q[c].k]; });
                for (size_t k : id) {
                    Job j = q[k]; double lo = std::min({b.x, b.dock, j.x}), hi = std::max({b.x, b.dock, j.x}); if (j.k < Lav) lo = std::min(lo, GALLEY), hi = std::max(hi, GALLEY);
                    std::vector<size_t> take{k};
                    if (j.k <= Clear && cf.tray > 1) for (size_t m : id) if (m != k && take.size() < size_t(cf.tray) && (j.k == Clear) == (q[m].k == Clear) && q[m].k <= Clear) { take.push_back(m); lo = std::min(lo, q[m].x); hi = std::max(hi, q[m].x); }
                    if (o && o->active() && lo < o->hi + .8 && hi > o->lo - .8) continue;                                            // other robot is out there
                    if (o && o->blocks && o->x > lo - .5 && o->x < hi + .5) continue;                                                // dead robot in the way
                    b.jobs.clear(); b.legs.clear(); for (size_t m : take) b.jobs.push_back(q[m]);
                    std::sort(b.jobs.begin(), b.jobs.end(), [](auto& a, auto& c) { return a.x < c.x; }); std::sort(take.rbegin(), take.rend()); for (size_t m : take) q.erase(q.begin() + m);
                    if (j.k < Clear) { double prep = 0; for (auto& a : b.jobs) prep += a.k == Meal ? 120 : 75; b.legs.push_back({GALLEY, prep, -1}); for (size_t m = 0; m < b.jobs.size(); ++m) b.legs.push_back({b.jobs[m].x, b.jobs[m].k == Meal ? 75. : 45., int(m)}); }
                    else if (j.k == Clear) { for (size_t m = 0; m < b.jobs.size(); ++m) b.legs.push_back({b.jobs[m].x, 60, int(m)}); b.legs.push_back({GALLEY, 45. * b.jobs.size(), -1}); }
                    else b.legs.push_back({j.x, j.k == Lav ? 480. : 420., 0});
                    b.leg = 0; b.work_left = b.legs[0].work_s; b.lo = lo; b.hi = hi; break;
                }
            }
            // ---- inputs to the supervisor
            Inputs in; in.now_s = t; in.link_time_s = link_t; in.phase = ph; in.seatbelt_sign = sign; in.vertical_g = g; in.in_dock = b.in_dock; in.dock_locked = b.in_dock && b.legs.empty();
            in.battery_c = b.hot ? 65 : 30; double near = 9;            // sleeping suites have the panel shut
            if (!b.in_dock) for (auto& p : ps) if (std::fabs(p.x - b.x) < 1.2 && !asleep(p, t / 3600)) near = std::min(near, std::hypot(p.x - b.x, .6));
            in.person_distance_m = near;
            if (cf.bad_day && i == 0 && !b.hot && t > 20 * 3600 && !b.in_dock && b.x > 5) { b.hot = true; b.fault_t = t; }
            if (cf.bad_day && i == 0 && t >= 8 * 3600 && t < 8 * 3600 + 2) in.crew_stop = true;
            if (b.c.state == State::SafeStop && b.stop_until > 0 && t >= b.stop_until) { in.crew_reset = true; b.stop_until = -1; ++R.resets; }
            const bool carrying = !b.legs.empty() && !b.jobs.empty() && b.jobs[0].k == Meal && b.leg > 0;
            State before = b.c.state; b.c = b.sup.step(in, {1.5, 60, carrying});
            if (b.c.state == State::SafeStop && before != State::SafeStop && !(std::fabs(g - 1) > .5)) b.stop_until = t + 180;                                                   // a person walks over after 3 min
            // ---- plant
            double kw = b.in_dock ? cf.docked : cf.waiting;
            auto giveback = [&] { for (size_t m = 0; m < b.jobs.size(); ++m) { bool done = false; for (size_t k = 0; k < b.leg && k < b.legs.size(); ++k) done |= b.legs[k].done == int(m); if (!done) q.push_back(b.jobs[m]); } b.jobs.clear(); b.legs.clear(); };
            if (b.c.state == State::Isolated) {
                if (!b.dead) { b.dead = true; b.blocks = !b.in_dock; giveback(); b.lo = b.hi = b.x; }
                if (b.blocks && t > b.fault_t + 600) { b.blocks = false; b.x = b.dock; b.in_dock = true; ++R.tows; }                                                           // two people roll it away after 10 min
                kw = 0;
            } else if (b.c.motors_enabled) {
                double target = b.dock; bool working = false;
                if (b.c.state == State::Working && !b.legs.empty()) target = b.legs[b.leg].x;
                else if (b.c.state == State::Stowing && !b.legs.empty()) giveback();
                if (b.c.state == State::Stowing && b.stow_start < 0) { b.stow_start = t; ++R.stowed_calls; }
                double d = target - b.x, s = std::min(b.c.max_speed_m_s, cf.vmax) * DT; if (!b.in_dock || !b.legs.empty()) { double nx = std::fabs(d) <= s ? target : b.x + std::copysign(s, d); if (nx != b.x) { kw = cf.moving; b.in_dock = false; } b.x = nx; }
                if (b.c.state == State::Working && !b.legs.empty() && b.x == target) {
                    working = true; b.in_dock = false; kw = cf.working; b.work_left -= DT;
                    if (b.work_left <= 0) {
                        int dn = b.legs[b.leg].done;
                        if (dn >= 0) { Job j = b.jobs[dn]; R.wait[j.k].push_back((t - j.t) / 60); if (j.k == Meal) { Job c{Clear, j.x, t + 2400}; plan.insert(std::upper_bound(plan.begin() + next, plan.end(), c, [](auto& a, auto& z) { return a.t < z.t; }), c); } }
                        if (++b.leg == b.legs.size()) { b.legs.clear(); b.jobs.clear(); b.lo = std::min(b.x, b.dock); b.hi = std::max(b.x, b.dock); } else b.work_left = b.legs[b.leg].work_s;
                    }
                }
                if (!working && b.legs.empty() && b.x == b.dock) { b.in_dock = true; }
                if (sign && ph == FlightPhase::Cruise && std::fabs(g - 1) > .5) ++R.moved_when_forbidden;
            }
            if (b.in_dock && b.stow_start >= 0) { R.max_stow = std::max(R.max_stow, t - b.stow_start); b.stow_start = -1; }
            if (b.c.state == State::Working) b.stow_start = -1;
            if (b.in_dock && !b.dead) b.soc = std::min(1.0, b.soc + cf.charge_kw * .9 * DT / 3600 / cf.kwh);
            b.soc -= kw * DT / 3600 / cf.kwh; R.kwh += kw * DT / 3600; b.min_soc = std::min(b.min_soc, b.soc); if (!b.in_dock && !b.dead) b.busy_s += DT;
            if (trace && steps % 20 == 0) *trace << t / 3600 << ',' << i << ',' << b.x / FT << ',' << name(b.c.state) << ',' << b.soc << ',' << b.in_dock << '\n';
        }
        bool out = false; for (auto& b : rb) out |= !b.in_dock; aisle += out;
        if (rb.size() > 1 && !rb[0].in_dock && !rb[1].in_dock && std::fabs(rb[0].x - rb[1].x) < .5) ++R.collisions;
    }
    for (auto& j : q) if (j.k == Meal || j.k == Drink) ++R.unfinished;
    for (auto& b : rb) { R.busy += b.busy_s / END / cf.robots; R.min_soc = std::min(R.min_soc, b.min_soc); }
    R.aisle = double(aisle) / steps; return R;
}

static double pct(std::vector<double> v, double p) { if (v.empty()) return 0; size_t k = std::min(v.size() - 1, size_t(p * v.size())); std::nth_element(v.begin(), v.begin() + k, v.end()); return v[k]; }

int main(int argc, char** argv) {
    const double F2 = 6.4 * FT; std::vector<Config> cs = {
        {"1 robot, 1 item", 1, {8.25 * FT, 0}, 1}, {"1 robot, tray of 3", 1, {8.25 * FT, 0}, 3},
        {"2 robots, 1 item, docks at both ends", 2, {8.25 * FT, 55 * FT}, 1}, {"2 robots, tray of 3, docks at both ends", 2, {8.25 * FT, 55 * FT}, 3},
        {"2 robots, tray of 3, both docks forward", 2, {8.25 * FT, F2}, 3}, {"2 robots, tray of 4, docks at both ends", 2, {8.25 * FT, 55 * FT}, 4}};
    size_t base = cs.size(); for (size_t i = 0; i < base; ++i) { Config c = cs[i]; c.bad_day = true; c.name += " | bad day"; cs.push_back(c); }
    for (double k : {.25, .5, .75, 1., 1.5}) { Config c = cs[3]; c.kwh = k; c.name += " | " + std::to_string(int(k * 1000)) + " Wh"; cs.push_back(c); Config s = cs[1]; s.kwh = k; s.name += " | " + std::to_string(int(k * 1000)) + " Wh"; cs.push_back(s); }
    for (double k : {.5, 1., 2.}) for (double c : {1., 2.}) { Config b = cs[base + 3]; b.kwh = k; b.charge_kw = c; b.name += " | " + std::to_string(int(k * 1000)) + " Wh, " + std::to_string(int(c)) + " kW"; cs.push_back(b); }
    { Config b = cs[3]; b.charge_kw = 2; b.name += " | 2000 Wh, 2 kW"; cs.push_back(b); }
    // Stretch 3: 0.3 m/s, 12 V 18 Ah lead-acid, 7 A charger, 43 W idle to 108 W busy (from 5 h and 2 h runtimes)
    for (bool bad : {false, true}) for (int pack = 0; pack < 3; ++pack) {
        Config b = cs[bad ? base + 3 : 3]; b.vmax = .3; b.docked = b.waiting = .043; b.working = b.moving = .108; b.kwh = pack == 2 ? 1. : .216; b.charge_kw = pack == 2 ? .5 : pack ? 2 : .084;
        if (pack == 1) { b.kwh = .5; b.charge_kw = .25; } b.name = std::string("Stretch 3 x2, ") + (pack == 0 ? "stock battery" : pack == 1 ? "500 Wh, 250 W" : "1000 Wh, 500 W") + (bad ? " | bad day" : ""); cs.push_back(b); }
    if (argc > 1 && !std::strcmp(argv[1], "--stretch")) { cs.erase(cs.begin(), cs.end() - 6); --argc; ++argv; }
    if (argc > 1 && !std::strcmp(argv[1], "--trace")) { std::cout << "hour,robot,station_ft,state,charge,in_dock\n"; fly(cs[base + 3], 3, &std::cout); return 0; }
    int N = argc > 1 ? std::atoi(argv[1]) : 200; bool ok = true; std::cout << "[\n";
    for (size_t ci = 0; ci < cs.size(); ++ci) {
        Result A; double busy = 0, aisle = 0, stow = 0, calls = 0, kwh = 0; std::vector<double> soc; for (int s = 0; s < N; ++s) { Result r = fly(cs[ci], 1000 + s); for (int k = 0; k < KINDS; ++k) A.wait[k].insert(A.wait[k].end(), r.wait[k].begin(), r.wait[k].end()); busy += r.busy / N; kwh += r.kwh / N; aisle += r.aisle / N; calls += r.stowed_calls / N; stow = std::max(stow, r.max_stow); soc.push_back(r.min_soc); A.resets += r.resets; A.unfinished += r.unfinished; A.moved_when_forbidden += r.moved_when_forbidden; A.collisions += r.collisions; A.tows += r.tows; }
        ok = ok && !A.moved_when_forbidden && !A.collisions;
        std::cout << " {\"name\":\"" << cs[ci].name << "\",\"flights\":" << N << ",\"busy\":" << busy << ",\"aisle_occupied\":" << aisle << ",\"kwh_per_robot\":" << kwh / cs[ci].robots << ",\"min_charge\":" << *std::min_element(soc.begin(), soc.end()) << ",\"longest_stow_s\":" << stow << ",\"stows_per_flight\":" << calls << ",\"resets_per_flight\":" << double(A.resets) / N << ",\"undelivered_per_flight\":" << double(A.unfinished) / N << ",\"collisions\":" << A.collisions << ",\"moved_in_severe_turbulence\":" << A.moved_when_forbidden;
        for (int k = 0; k < KINDS; ++k) { double late = 0; for (double w : A.wait[k]) late += w > DEADLINE_MIN[k]; std::cout << ",\"" << KN[k] << "\":{\"per_flight\":" << double(A.wait[k].size()) / N << ",\"median_min\":" << pct(A.wait[k], .5) << ",\"p95_min\":" << pct(A.wait[k], .95) << ",\"late\":" << late / std::max<size_t>(1, A.wait[k].size()) << "}"; }
        std::cout << "}" << (ci + 1 < cs.size() ? ",\n" : "\n");
    }
    std::cout << "]\n"; return ok ? 0 : 1;
}
