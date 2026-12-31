#include "grababot_bridge.hpp"
#include <csignal>
#include <cstdlib>
#include <iostream>

namespace {
grababot::UdpKernelBridge* g_bridge = nullptr;

void handle_signal(int) {
    if (g_bridge) {
        g_bridge->stop();
    }
}
} // namespace

int main(int argc, char** argv) {
    uint16_t port = grababot::kDefaultCommandPort;
    if (argc > 1) {
        port = static_cast<uint16_t>(std::atoi(argv[1]));
    }

    grababot::SafetyWatchdog watchdog(1.80, 120.0);
    grababot::KinematicsEngine ik({0.25, 0.65, 0.55, 0.20, 0.10, 0.08});
    grababot::UdpKernelBridge bridge(watchdog, ik);

    if (!bridge.bind_port(port)) {
        std::cerr << "[GrabABot Bridge] Failed to bind UDP port " << port << "\n";
        return 1;
    }

    g_bridge = &bridge;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    bridge.run_loop();
    return 0;
}
