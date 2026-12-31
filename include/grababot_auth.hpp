#pragma once
// SHA-256 (FIPS 180-4) and HMAC-SHA-256 (RFC 2104). No allocation. Checked against published vectors in tests.

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

namespace grababot {

class Sha256 {
public:
    using Digest = std::array<uint8_t, 32>;

    void update(const void* data, std::size_t n) noexcept {
        const auto* p = static_cast<const uint8_t*>(data);
        total_ += n;
        while (n--) {
            block_[used_++] = *p++;
            if (used_ == 64) { compress(); used_ = 0; }
        }
    }

    Digest finish() noexcept {
        const uint64_t bits = total_ * 8;
        const uint8_t one = 0x80, zero = 0;
        update(&one, 1);
        while (used_ != 56) update(&zero, 1);
        uint8_t len[8];
        for (int i = 0; i < 8; ++i) len[i] = static_cast<uint8_t>(bits >> (56 - 8 * i));
        update(len, 8);
        Digest d{};
        for (int i = 0; i < 32; ++i) d[i] = static_cast<uint8_t>(h_[i / 4] >> (24 - 8 * (i % 4)));
        return d;
    }

private:
    static uint32_t rotr(uint32_t x, int n) noexcept { return (x >> n) | (x << (32 - n)); }

    void compress() noexcept {
        static constexpr uint32_t k[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
        uint32_t w[64];
        for (int i = 0; i < 16; ++i)
            w[i] = uint32_t(block_[4 * i]) << 24 | uint32_t(block_[4 * i + 1]) << 16 | uint32_t(block_[4 * i + 2]) << 8 | block_[4 * i + 3];
        for (int i = 16; i < 64; ++i) {
            const uint32_t a = w[i - 15], b = w[i - 2];
            w[i] = w[i - 16] + (rotr(a, 7) ^ rotr(a, 18) ^ (a >> 3)) + w[i - 7] + (rotr(b, 17) ^ rotr(b, 19) ^ (b >> 10));
        }
        auto s = h_;
        for (int i = 0; i < 64; ++i) {
            const uint32_t t1 = s[7] + (rotr(s[4], 6) ^ rotr(s[4], 11) ^ rotr(s[4], 25)) + ((s[4] & s[5]) ^ (~s[4] & s[6])) + k[i] + w[i];
            const uint32_t t2 = (rotr(s[0], 2) ^ rotr(s[0], 13) ^ rotr(s[0], 22)) + ((s[0] & s[1]) ^ (s[0] & s[2]) ^ (s[1] & s[2]));
            s = {t1 + t2, s[0], s[1], s[2], s[3] + t1, s[4], s[5], s[6]};
        }
        for (int i = 0; i < 8; ++i) h_[i] += s[i];
    }

    std::array<uint32_t, 8> h_{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::array<uint8_t, 64> block_{};
    std::size_t used_{0};
    uint64_t total_{0};
};

class HmacKey {
public:
    explicit HmacKey(const std::string& key = {}) {
        std::array<uint8_t, 64> k{};
        if (key.size() > 64) {
            Sha256 h;
            h.update(key.data(), key.size());
            const auto d = h.finish();
            std::memcpy(k.data(), d.data(), d.size());
        } else if (!key.empty()) {
            std::memcpy(k.data(), key.data(), key.size());
        }
        for (std::size_t i = 0; i < 64; ++i) { inner_[i] = k[i] ^ 0x36; outer_[i] = k[i] ^ 0x5c; }
    }

    Sha256::Digest sign(const void* data, std::size_t n) const noexcept {
        Sha256 in, out;
        in.update(inner_.data(), 64);
        in.update(data, n);
        const auto d = in.finish();
        out.update(outer_.data(), 64);
        out.update(d.data(), d.size());
        return out.finish();
    }

    // Frames carry the first 16 bytes. Compared without an early exit, so timing says nothing.
    void tag(const void* data, std::size_t n, uint8_t out[16]) const noexcept { std::memcpy(out, sign(data, n).data(), 16); }
    bool check(const void* data, std::size_t n, const uint8_t tag[16]) const noexcept {
        const auto d = sign(data, n);
        uint8_t diff = 0;
        for (int i = 0; i < 16; ++i) diff |= static_cast<uint8_t>(d[i] ^ tag[i]);
        return diff == 0;
    }

private:
    std::array<uint8_t, 64> inner_{}, outer_{};
};

} // namespace grababot
