#include "grababot_nodes.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <random>
#include <sys/socket.h>
#include <unistd.h>

namespace grababot {

using namespace firmware;

NodeConfig node_config(std::size_t node, const ArmLimits& lim) {
    NodeConfig c;
    c.id = static_cast<uint8_t>(node);
    if (node == kGripper) {
        c.gripper = true;
        c.min_pos = 0.0f;
        c.max_pos = static_cast<float>(kJawOpen);
        c.max_load = 160.0f;
    } else {
        c.min_pos = static_cast<float>(lim.min_rad[node] - 0.02);
        c.max_pos = static_cast<float>(lim.max_rad[node] + 0.02);
    }
    return c;
}

uint32_t random_u32() {
    std::random_device rd;
    return static_cast<uint32_t>(rd());
}

void SimMotor::configure(std::size_t node, double start) {
    gripper_ = node == kGripper;
    pos_ = start;
    sag_ = node == 1 || node == 2 ? 2.0 : 0.0;       // shoulder and elbow carry weight
}

void SimMotor::step(const Output& out, double dt) {
    if (gripper_) {
        vel_ = 0.0;
        if (out.brake) return;                        // the jaw is locked and keeps its force
        const bool touching = object_width > 0.0 && pos_ <= object_width;
        if (out.pwm > 0.0f && touching) force_ += (out.pwm * 150.0 - force_) * std::min(1.0, dt / 0.03);
        else if (out.pwm > 0.0f) { vel_ = -0.6 * out.pwm; force_ = 0.0; }
        else if (force_ > 0.5) force_ *= std::max(0.0, 1.0 - dt / 0.03);
        else { force_ = 0.0; vel_ = -0.4 * out.pwm; }
        const double next = std::clamp(pos_ + vel_ * dt, 0.0, kJawOpen);
        pos_ = vel_ < 0.0 && object_width > 0.0 && pos_ > object_width ? std::max(next, object_width) : next;
        return;
    }
    if (out.brake || jammed) { vel_ = 0.0; load_ = 0.0; return; }
    load_ = 40.0 * out.pwm;
    vel_ += (load_ - 4.0 * vel_ - sag_) * dt;
    pos_ += vel_ * dt;
}

Sensors SimMotor::sensors() const {
    Sensors s;
    s.position = static_cast<float>(pos_);
    s.velocity = static_cast<float>(vel_);
    s.load = static_cast<float>(gripper_ ? force_ : load_);
    s.contact = static_cast<float>(contact_n);
    s.temperature_c = static_cast<float>(temperature_c);
    s.encoder_ok = encoder_ok;
    return s;
}

SimBus::SimBus(const Joints& start) {
    connected.fill(true);
    node_.reserve(kNodes);
    for (std::size_t i = 0; i < kNodes; ++i) {
        motor[i].configure(i, i == kGripper ? kJawOpen : start[i]);
        node_.emplace_back(node_config(i), random_u32() | 1u);
    }
}

void SimBus::reboot(std::size_t i) { node_[i] = ActuatorNode(node_config(i), random_u32() | 1u); }

void SimBus::exchange(const Setpoints& out, double dt) {
    const int steps = std::max(1, static_cast<int>(std::lround(dt / 0.001)));
    for (std::size_t i = 0; i < kNodes; ++i) {
        age_[i] += dt;
        if (connected[i]) node_[i].on_setpoint(out[i]);
        for (int k = 0; k < steps; ++k) motor[i].step(node_[i].step(motor[i].sensors(), 0.001f), 0.001);
        if (connected[i]) { fb_[i] = node_[i].feedback(); age_[i] = 0.0; }
    }
}

UdpNodeBus::UdpNodeBus(const std::string& host, uint16_t base_port, HmacKey key) : key_(key) {
    in_addr ip{};
    if (::inet_pton(AF_INET, host.c_str(), &ip) != 1 || base_port > 65535 - kNodes) return;
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) return;
    ::fcntl(fd_, F_SETFL, ::fcntl(fd_, F_GETFL, 0) | O_NONBLOCK);
    for (std::size_t i = 0; i < kNodes; ++i) {
        addr_[i].sin_family = AF_INET;
        addr_[i].sin_addr = ip;
        addr_[i].sin_port = htons(static_cast<uint16_t>(base_port + i));
    }
}

UdpNodeBus::~UdpNodeBus() {
    if (fd_ >= 0) ::close(fd_);
}

void UdpNodeBus::exchange(const Setpoints& out, double dt) {
    uint8_t buf[80];
    for (auto& a : age_) a += dt;
    // Read first, so a pause in this program is not mistaken for silent nodes.
    for (int n = 0; n < 512; ++n) {
        const ssize_t got = ::recv(fd_, buf, sizeof(buf), 0);
        if (got < 0) break;
        if (got != 64 || !key_.check(buf, 48, buf + 48)) continue;
        FeedbackFrame f;
        std::memcpy(&f, buf, sizeof(f));
        if (!intact(f) || f.node >= kNodes) continue;
        const auto& old = fb_[f.node];
        const bool first = old.boot_id == 0;
        if (!first && f.boot_id == old.boot_id && f.seq < old.seq) continue;             // out of order, or a recording
        if (!first && f.boot_id != old.boot_id && age_[f.node] < 0.2) continue;          // a restart is believed only after silence
        fb_[f.node] = f;
        age_[f.node] = 0.0;
    }
    for (std::size_t i = 0; i < kNodes; ++i) {
        std::memcpy(buf, &out[i], 48);
        key_.tag(buf, 48, buf + 48);
        (void)::sendto(fd_, buf, 64, 0, reinterpret_cast<const sockaddr*>(&addr_[i]), sizeof(addr_[i]));
    }
}

} // namespace grababot
