// The robot daemon. By default it drives simulated motors and accepts commands from this computer only.
#include "grababot_bridge.hpp"
#include "grababot_cli.hpp"

#include <cstdlib>
#include <memory>

using namespace grababot;

namespace {
UdpKernelBridge* g_bridge = nullptr;
void handle_signal(int) { if (g_bridge) g_bridge->stop(); }

int usage() {
    std::cerr << "grababot_daemon [port] [--bind ADDRESS] [--key-file FILE] [--nodes HOST[:PORT]] [--sim-object METRES]\n"
                 "  port          command port, default 5570\n"
                 "  --bind        address to listen on, default 127.0.0.1. Anything else needs a key.\n"
                 "  --key-file    shared secret, at least 32 characters\n"
                 "  --nodes       real or simulated actuator nodes over UDP, default: motors simulated in this program\n"
                 "  --sim-object  width of the thing the simulated gripper finds, default 0.05, 0 for nothing\n";
    return 2;
}
} // namespace

int main(int argc, char** argv) {
    uint16_t port = kDefaultCommandPort, node_port = kDefaultNodePort;
    std::string bind = "127.0.0.1", key, nodes;
    double object = 0.05;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a[0] != '-') { if (!cli::parse_port(a, port)) return usage(); continue; }
        if (i + 1 >= argc) return usage();
        const std::string v = argv[++i];
        if (a == "--bind") bind = v;
        else if (a == "--key-file") { if (!cli::read_key(v, key)) return 1; }
        else if (a == "--nodes") {
            nodes = v.substr(0, v.find(':'));
            if (v.find(':') != std::string::npos && !cli::parse_port(v.substr(v.find(':') + 1), node_port)) return usage();
        }
        else if (a == "--sim-object") {
            char* end = nullptr;
            object = std::strtod(v.c_str(), &end);
            if (end == v.c_str() || *end || !(object >= 0.0 && object < kJawOpen)) return usage();
        }
        else return usage();
    }

    grababot::SafetyWatchdog watchdog(1.80, 120.0);
    grababot::KinematicsEngine ik({0.25, 0.65, 0.55, 0.20, 0.10, 0.08});
    grababot::ActuatorBus bus;
    bus.register_default_6dof_fleet("127.0.0.1", grababot::kDefaultActuatorBasePort);
    grababot::SCurveProfiler profiler(1.8, 4.5);

    grababot::UdpKernelBridge bridge(watchdog, ik, bus, profiler);

    if (!bridge.bind_port(port)) {
        std::cerr << "[GrabABot Bridge] Failed to bind UDP port " << port << "\n";
        return 1;
    }

    const ArmLimits limits;
    SafetyWatchdog watchdog(limits.max_reach_m, limits.max_force_n, limits.floor_z);
    const KinematicsEngine arm({0.25, 0.65, 0.55, 0.20, 0.10, 0.08}, limits);
    std::unique_ptr<NodeBus> bus;
    if (nodes.empty()) {
        auto sim = std::make_unique<SimBus>(Joints{0.0, 2.0, -2.2, 0.0, 0.2, 0.0});
        sim->motor[kGripper].object_width = object;
        bus = std::move(sim);
        std::cout << "[GrabABot] Motors are SIMULATED.\n";
    } else {
        auto udp = std::make_unique<UdpNodeBus>(nodes, node_port, HmacKey(key));
        if (!udp->ok()) { std::cerr << "--nodes needs an IPv4 address\n"; return 1; }
        bus = std::move(udp);
    }
    ArmController controller(watchdog, arm, *bus);
    UdpKernelBridge bridge(controller, arm, HmacKey(key));
    if (!bridge.bind_port(port, bind)) {
        std::cerr << "[GrabABot] Cannot listen on " << bind << ":" << port << "\n";
        return 1;
    }
    g_bridge = &bridge;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    bridge.run_loop();
}
