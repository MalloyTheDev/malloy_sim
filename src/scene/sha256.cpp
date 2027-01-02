#include <malloy/scene/model_files.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>

namespace malloy::scene
{
namespace
{
// The names are those of FIPS 180-4, sections 4 to 6.
constexpr std::size_t block_bytes = 64;

constexpr std::array<std::uint32_t, 64> k{
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
    0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
    0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
    0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
    0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
    0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
    0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
    0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
    0xc67178f2};

using State = std::array<std::uint32_t, 8>;

void take_block(State& h, std::span<const std::uint8_t> block)
{
    std::array<std::uint32_t, 64> w{};
    for (std::size_t i = 0; i < block_bytes; ++i)
    {
        w[i / 4] = (w[i / 4] << 8U) | block[i];
    }
    for (std::size_t i = 16; i < w.size(); ++i)
    {
        const std::uint32_t a = w[i - 15];
        const std::uint32_t b = w[i - 2];
        w[i] = w[i - 16] + (std::rotr(a, 7) ^ std::rotr(a, 18) ^ (a >> 3U)) + w[i - 7] +
               (std::rotr(b, 17) ^ std::rotr(b, 19) ^ (b >> 10U));
    }
    State v = h;
    for (std::size_t i = 0; i < w.size(); ++i)
    {
        const std::uint32_t t1 =
            v[7] + (std::rotr(v[4], 6) ^ std::rotr(v[4], 11) ^ std::rotr(v[4], 25)) +
            ((v[4] & v[5]) ^ (~v[4] & v[6])) + k[i] + w[i];
        const std::uint32_t t2 =
            (std::rotr(v[0], 2) ^ std::rotr(v[0], 13) ^ std::rotr(v[0], 22)) +
            ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]));
        v = {t1 + t2, v[0], v[1], v[2], v[3] + t1, v[4], v[5], v[6]};
    }
    for (std::size_t i = 0; i < h.size(); ++i)
    {
        h[i] += v[i];
    }
}
} // namespace

std::string sha256(std::span<const std::uint8_t> bytes)
{
    State h{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
            0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::uint64_t bits = static_cast<std::uint64_t>(bytes.size()) * 8;
    for (; bytes.size() >= block_bytes; bytes = bytes.subspan(block_bytes))
    {
        take_block(h, bytes.first(block_bytes));
    }
    // What is left, a 1 bit, zeros, and the length in bits at the end of one block or of two.
    std::array<std::uint8_t, 2 * block_bytes> last{};
    std::copy(bytes.begin(), bytes.end(), last.begin());
    last[bytes.size()] = 0x80;
    const std::size_t size = bytes.size() + 9 <= block_bytes ? block_bytes : last.size();
    for (std::size_t i = size; bits != 0; bits >>= 8U)
    {
        last[--i] = static_cast<std::uint8_t>(bits & 0xFFU);
    }
    for (std::size_t at = 0; at < size; at += block_bytes)
    {
        take_block(h, std::span{last}.subspan(at, block_bytes));
    }

    std::string out;
    for (const std::uint32_t word : h)
    {
        for (int shift = 28; shift >= 0; shift -= 4)
        {
            out += "0123456789abcdef"[(word >> shift) & 0xFU];
        }
    }
    return out;
}
} // namespace malloy::scene
