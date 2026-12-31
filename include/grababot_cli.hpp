#pragma once
// Command line and key file handling shared by the two programs.
#include <charconv>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

namespace grababot::cli {

inline bool parse_port(const std::string& s, uint16_t& out) {
    unsigned v = 0;
    const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
    if (r.ec != std::errc{} || r.ptr != s.data() + s.size() || v > 65535) return false;
    out = static_cast<uint16_t>(v);
    return true;
}

inline bool read_key(const std::string& path, std::string& key) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { std::cerr << "Cannot read key file " << path << "\n"; return false; }
    key.assign(std::istreambuf_iterator<char>(f), {});
    while (!key.empty() && std::strchr(" \t\r\n", key.back())) key.pop_back();
    if (key.size() < 32) { std::cerr << "Key is too short. Make one with: openssl rand -hex 32\n"; return false; }
    return true;
}

inline bool is_loopback(const std::string& address) { return address.rfind("127.", 0) == 0; }

} // namespace grababot::cli
