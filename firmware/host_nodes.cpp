// Runs the seven actuator nodes on a computer, with simulated motors, over the same UDP frames a board would use.
// This is also the reference for a board port: receive a frame, call on_setpoint, reply with feedback,
// and call step at 1 kHz.
#include "actuator_node.hpp"
#include "grababot_cli.hpp"
#include "grababot_nodes.hpp"

#include <arpa/inet.h>
#include <chrono>
#include <csignal>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace grababot;

namespace { volatile std::sig_atomic_t g_run = 1; }

int main(int argc, char** argv) {
    uint16_t port = kDefaultNodePort;
    std::string key, bind = "127.0.0.1";
    for (int i = 1; i < argc; i += 2) {
        const std::string a = argv[i], v = i + 1 < argc ? argv[i + 1] : "";
        if (a == "--port" && cli::parse_port(v, port) && port <= 65535 - kNodes) continue;
        if (a == "--key-file") { if (!cli::read_key(v, key)) return 1; continue; }
        if (a == "--bind" && !v.empty()) { bind = v; continue; }
        std::cerr << "grababot_nodes [--port FIRST_PORT] [--bind ADDRESS] [--key-file FILE]\n";
        return 2;
    }
    if (key.empty() && !cli::is_loopback(bind)) { std::cerr << "Refusing to use the network without --key-file.\n"; return 1; }
    std::signal(SIGINT, [](int) { g_run = 0; });
    std::signal(SIGTERM, [](int) { g_run = 0; });

    const HmacKey secret(key);
    const Joints start{0.0, 2.0, -2.2, 0.0, 0.2, 0.0};
    std::vector<firmware::ActuatorNode> node;
    std::array<SimMotor, kNodes> motor;
    std::array<pollfd, kNodes> fd{};
    for (std::size_t i = 0; i < kNodes; ++i) {
        node.emplace_back(node_config(i), random_u32() | 1u);
        motor[i].configure(i, i == kGripper ? kJawOpen : start[i]);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<uint16_t>(port + i));
        fd[i] = {::socket(AF_INET, SOCK_DGRAM, 0), POLLIN, 0};
        if (fd[i].fd < 0 || ::inet_pton(AF_INET, bind.c_str(), &a.sin_addr) != 1 || ::bind(fd[i].fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) < 0) {
            std::cerr << "Cannot listen on " << bind << ":" << port + i << "\n";
            return 1;
        }
    }
    std::cout << "[GrabABot nodes] SIMULATED motors on UDP ports " << port << " to " << port + kNodes - 1 << std::endl;

    using clock = std::chrono::steady_clock;
    auto done = clock::now();
    while (g_run) {
        ::poll(fd.data(), kNodes, 1);
        for (std::size_t i = 0; i < kNodes; ++i) {
            uint8_t buf[80];
            sockaddr_in peer{};
            socklen_t len = sizeof(peer);
            ssize_t got;
            while ((got = ::recvfrom(fd[i].fd, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer), &len)) >= 0) {
                if (got != 64 || !secret.check(buf, 48, buf + 48)) continue;
                firmware::SetpointFrame f;
                std::memcpy(&f, buf, sizeof(f));
                node[i].on_setpoint(f);          // ignored frames still get an answer, so a new kernel can learn the boot id
                const auto r = node[i].feedback();
                std::memcpy(buf, &r, sizeof(r));
                secret.tag(buf, 48, buf + 48);
                (void)::sendto(fd[i].fd, buf, 64, 0, reinterpret_cast<const sockaddr*>(&peer), len);
            }
        }
        const auto now = clock::now();
        if (now - done > std::chrono::milliseconds(50)) done = now - std::chrono::milliseconds(50);
        for (; done + std::chrono::milliseconds(1) <= now; done += std::chrono::milliseconds(1))
            for (std::size_t i = 0; i < kNodes; ++i) motor[i].step(node[i].step(motor[i].sensors(), 0.001f), 0.001);
    }
    for (auto& f : fd) ::close(f.fd);
}
