#include <malloy/model/detail/exact_side.hpp>

#include <test_check.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>

#include <malloy/math/math.hpp>

// The side of a plane without rounding, against whole numbers and against fractions.
namespace
{
using malloy::math::Real;
using malloy::math::Vec3;
using namespace malloy::model::detail;

struct Case
{
    int sign; // worked out with Python's fractions from these very numbers
    std::array<Vec3, 4> at;
};

const std::array<Case, 24>& hard_cases()
{
    static const std::array<Case, 24> cases{{
        {-1,
         {{{-0x1.1918e2e13016bp-11, -0x1.20b41bf5f131dp-4, 0x1.63d4f27039790p-4},
           {-0x1.b6bf71571c365p-12, 0x1.75a2dcdb44ae8p-2, -0x1.a273ddc05c020p-5},
           {-0x1.5878e5d04049dp-4, -0x1.cf499ac1c7ba9p-8, -0x1.a7d5924469f10p-8},
           {-0x1.0f9f1e6b336dap-4, 0x1.8f90d9f9d368bp-1, -0x1.ecbc3267269f6p-3}}}},
        {1,
         {{{0x1.f67c3c1eb6638p-15, 0x1.57ad48db8f192p-13, 0x1.616304bc48a4ap-12},
           {0x1.60c07ec3a6aa2p-11, 0x1.23b9b59b58088p-21, 0x1.9a98e460f6a42p-14},
           {0x1.0322c20e37860p-22, -0x1.960befc09ec2fp-21, -0x1.f2d4a49863921p-11},
           {0x1.79bc371cbdc40p-11, -0x1.4ce9b5e7917f6p-12, -0x1.1864e73e262d5p-9}}}},
        {-1,
         {{{0x1.07fe6198b65f9p+9, -0x1.389920c048736p+18, -0x1.53a01f8b1c0d6p+18},
           {0x1.81dcda1b1bf2fp+14, 0x1.a1bd8dfdc4a65p+11, 0x1.50914e91d65eep+11},
           {0x1.58999412dae41p+8, 0x1.0a069978f76b4p+13, 0x1.b2cb98d72dafdp+14},
           {0x1.1c61220391e27p+15, 0x1.5f5f3bf15a3bep+19, 0x1.8c662fe19797dp+19}}}},
        {1,
         {{{-0x1.201492152c87fp-200, -0x1.52fe06f6f4927p-204, -0x1.6f27e7590a5acp-210},
           {-0x1.c9cd646b90cd6p-211, 0x1.94ea384cca00ap-201, -0x1.a814e76c24933p-212},
           {-0x1.09573fe3a403fp-209, 0x1.2b06bac5894ffp-203, 0x1.5df365ae90565p-213},
           {-0x1.74993de8d9810p-199, -0x1.f1bbf2ae0a369p-201, -0x1.c0ec9bad34407p-209}}}},
        {-1,
         {{{-0x1.1a663f235c1afp+188, 0x1.cbf4b8269aaa5p+198, -0x1.287f154e899a2p+189},
           {-0x1.91a35bd5db62ap+188, -0x1.d6468581a362fp+193, -0x1.16fecfe5e8675p+189},
           {0x1.9fc2594064258p+195, 0x1.5774ad61311b5p+195, 0x1.be3d272cd9c0fp+195},
           {0x1.b3a42b201665dp+195, 0x1.eb0e5435249b9p+198, 0x1.d26dadb9329c5p+195}}}},
        {1,
         {{{-0x1.bde45da8810b4p-6, 0x1.b35e1e21fb78dp-16, 0x1.04c4b3722f80cp-2},
           {0x1.254a74e5f1ab5p-7, -0x1.2d3a571413e76p-9, 0x1.cee98c7be3ba7p-8},
           {0x1.a784626276bb4p-2, 0x1.a8c3d1b09c8a4p-2, 0x1.680e0a8ab38bcp-1},
           {0x1.5f035e9450bf8p-1, 0x1.342173bac0217p-1, 0x1.c3765b4baed99p-2}}}},
        {1,
         {{{0x1.00d7bc3795f7dp-13, 0x1.13f755c0164a4p-17, -0x1.0ade9e84e4444p-17},
           {-0x1.4b8e68a3d1e29p-17, 0x1.3d57bad073648p-26, -0x1.7f7a7033e951dp-22},
           {-0x1.02a6065e68444p-11, 0x1.8a38e587181b2p-11, -0x1.9a3893c05ebc5p-22},
           {0x1.488b8a6f46d70p-13, 0x1.07d296b52184ep-13, -0x1.d6517634b3e62p-17}}}},
        {-1,
         {{{-0x1.a36c8871ffd7fp+12, -0x1.6ff7143f01a3ap+12, 0x1.4b781857a270ap+12},
           {0x1.02094da35272fp+13, 0x1.ca7b5b390b3b4p+15, -0x1.15c600840d711p+19},
           {-0x1.10cd6521464ccp+17, 0x1.15a944db8c2adp+10, 0x1.c027a95d9835bp+12},
           {0x1.82984b529437cp+9, 0x1.9c7c78b12b06dp+14, -0x1.132f10535e2c3p+18}}}},
        {1,
         {{{0x1.aae20deb4770ap-201, 0x1.c7a22628ba4b1p-201, -0x1.2c83b112a3ab3p-207},
           {0x1.2d9b399c0b13dp-210, 0x1.8a4c237655883p-204, -0x1.631969dcc618ep-205},
           {-0x1.80541b5504156p-200, 0x1.fd2a42e8984a1p-210, -0x1.1e621841dcbb8p-213},
           {0x1.07ff6161ce858p-204, -0x1.f706c64893548p-204, -0x1.00a1900723278p-204}}}},
        {1,
         {{{-0x1.714592c655d24p+187, -0x1.243ac6b6a7a97p+192, 0x1.8470e84b88280p+187},
           {0x1.337e648d9ee48p+195, -0x1.7aca195f4a11fp+194, -0x1.feb395505a3aep+191},
           {-0x1.66fc12df766eap+195, -0x1.3392a2c7655e2p+195, -0x1.0457bc43578ebp+199},
           {0x1.d291c5ba6c512p+195, -0x1.46a2304d5a5c0p+195, -0x1.2b4dd43514394p+196}}}},
        {1,
         {{{-0x1.e48362efd5e0dp-8, 0x1.adb422a5276a4p-9, 0x1.c872821434950p-12},
           {0x1.77dcbbf21992cp-1, -0x1.4ebb3d9723f7cp-2, -0x1.b6c525fa48789p-11},
           {0x1.2d18c233b66a9p-9, 0x1.52ab60b53eb8fp-8, -0x1.de76391dba31ap-9},
           {-0x1.0b15313ebd2d3p-3, 0x1.0d7e3510f41f9p-4, -0x1.2252799dce0f1p-8}}}},
        {-1,
         {{{-0x1.eb0c04cdccf77p-16, -0x1.a25ffd3444862p-23, -0x1.0fd4e8278b964p-11},
           {0x1.e55b0fb6e2337p-12, 0x1.e063cb35fca43p-18, 0x1.150a11f69f5bcp-17},
           {-0x1.fa27a3afa8215p-13, -0x1.e9632eaa7a51bp-22, 0x1.8ebfddbbbc657p-18},
           {0x1.702bf1586e6f8p-11, 0x1.96aeff7e21a85p-17, 0x1.4656b6a7d4810p-11}}}},
        {1,
         {{{0x1.b86040bd5a23cp+13, 0x1.b3badf1fbbaecp+15, 0x1.9f2b2591815f5p+12},
           {0x1.2a15a17611da5p+11, -0x1.36dd722480c0fp+8, -0x1.24970a6cee402p+7},
           {0x1.eb6865daa4909p+12, -0x1.3ddeb78f8442ep+15, -0x1.b7ce38fa68170p+18},
           {-0x1.dab074c828feep+13, -0x1.37f2f1cd56a78p+17, -0x1.fdff21032afccp+18}}}},
        {-1,
         {{{0x1.8b41d94aee1c1p-200, 0x1.a1e359913d043p-209, 0x1.76de15e58c370p-210},
           {-0x1.0d9b2b2c96e03p-203, -0x1.3d938c80e811dp-201, 0x1.5bf3db64c075fp-212},
           {-0x1.83eeb911ec960p-206, 0x1.d70e204a2a622p-201, 0x1.bc68811a81135p-211},
           {-0x1.0e596a8621386p-198, 0x1.ea9d03c8a1464p-202, -0x1.9c356c424ef1fp-210}}}},
        {-1,
         {{{-0x1.12f471c61b63ep+190, 0x1.84652c7c92b2ap+191, -0x1.bb311cfd2acf1p+196},
           {0x1.5e5685d74e467p+190, 0x1.0e6f99190ae85p+195, -0x1.31df4480a94bfp+193},
           {-0x1.b1958ca2a19b8p+188, 0x1.87c5b8f577107p+194, 0x1.39a340d4ba623p+198},
           {-0x1.996fd5ced9a69p+190, -0x1.784f062ecc610p+193, -0x1.79be28ada6986p+198}}}},
        {-1,
         {{{0x1.b13b903cdb798p-2, 0x1.6b0131198b2f2p-11, 0x1.75798fc5fb40ap-10},
           {0x1.ae15cab45bb0ap-12, -0x1.302a176991433p-8, 0x1.abdd9a70eddd1p-11},
           {0x1.eb96aef132d86p-1, 0x1.c0f7c24d4aaf4p-6, -0x1.d2120735af920p-4},
           {0x1.b1a715af88907p-3, -0x1.02c9f1465fdd5p-9, 0x1.25b42e7f39179p-10}}}},
        {1,
         {{{-0x1.a44f242c1cbc1p-22, 0x1.25a26a6a8e9a3p-23, 0x1.c46b9d1aa8c69p-11},
           {-0x1.3f2c2f4afce27p-19, -0x1.367960dd2c54cp-23, -0x1.449a04e80ef54p-12},
           {0x1.dac48094d9ddcp-24, 0x1.94d5d687dcf77p-19, -0x1.dd7d67a99395fp-16},
           {0x1.f8e3c8d520f9ap-22, 0x1.58b477ebdb462p-18, -0x1.6a6c6e8d7cadfp-11}}}},
        {1,
         {{{0x1.715a288a679bep+16, -0x1.327873fcb9ca5p+13, 0x1.12e17530f0af1p+16},
           {-0x1.5cb89290ebc29p+9, 0x1.5ae39a5b37f96p+15, -0x1.6190a9779d3d8p+9},
           {0x1.464e8a1ad3d48p+9, 0x1.651498ec33da3p+9, -0x1.805fabc4557f3p+11},
           {0x1.011fc68555ec4p+17, -0x1.7b5f3af529214p+15, 0x1.79950f99bb13dp+16}}}},
        {-1,
         {{{0x1.8badc1a847dbap-200, 0x1.dcc34ac4b4611p-208, -0x1.07540bfe4163ep-204},
           {0x1.0ce0053bed3fbp-210, -0x1.cb905d342cbdap-205, -0x1.49213dc44f01fp-200},
           {0x1.1afc99ae32b50p-214, 0x1.f51f1a85b35bap-207, 0x1.6f7e670ad5972p-212},
           {0x1.a7355350e80b6p-201, -0x1.cee4ecb567651p-205, -0x1.4017afcce91e1p-200}}}},
        {-1,
         {{{0x1.73cbf4e9393e2p+186, -0x1.8c4562bfea61bp+195, 0x1.c7396e6d567e7p+188},
           {0x1.c48018933aeffp+193, -0x1.e4ffe5bccdb73p+188, -0x1.46eb84b507335p+196},
           {-0x1.6dccada60b173p+195, -0x1.5381567c8cb3fp+192, 0x1.83e7629b22271p+198},
           {0x1.a1cdc5d85e2b2p+192, -0x1.09f718cccdd31p+196, -0x1.e2420a507e4f0p+195}}}},
        {1,
         {{{-0x1.5a9e39f1d3a80p-1, -0x1.c5eb7379b0af4p-6, 0x1.b03f3af804a04p-11},
           {-0x1.44e8fa78f5d77p-7, 0x1.f55dbb4fe4a29p-11, 0x1.06d46b2f43950p-2},
           {-0x1.fabd8e937b600p-8, 0x1.9e48a78af7410p-4, 0x1.eeb6e919a9979p-14},
           {-0x1.881a8dbbb0f54p-1, -0x1.a53cce509dde3p-4, 0x1.3380aedab6a56p-3}}}},
        {-1,
         {{{-0x1.81809dbda61e1p-22, -0x1.046555f367004p-17, -0x1.24bf26732374cp-19},
           {-0x1.a059b76127f77p-14, -0x1.2faaabb6e10f8p-18, 0x1.0df4ebb4fe3f0p-21},
           {0x1.22a36cea22f1fp-17, -0x1.cc8fb4b7742cfp-15, 0x1.39f194c406a2cp-21},
           {-0x1.410cee0b6895ap-18, 0x1.8030963e25d8ap-18, -0x1.87b3152cb94c9p-19}}}},
        {-1,
         {{{-0x1.34785381d4bd8p+7, 0x1.0b9c1e69a5899p+16, 0x1.836bbd66d0ea7p+15},
           {0x1.159f7d2d178c1p+9, -0x1.273ccf7ba9857p+11, -0x1.e126ba304f165p+9},
           {0x1.4017dabb0c0bcp+7, 0x1.745943329db6fp+10, 0x1.a97f62b6e19c5p+9},
           {0x1.8b747a49a80cfp+10, -0x1.5032d61c97474p+17, -0x1.e3b02fa0b8856p+16}}}},
        {1,
         {{{-0x1.4a504519662ebp-202, -0x1.2f4712328348fp-203, -0x1.28404bbac28eap-203},
           {0x1.b751d348a4cfap-208, 0x1.61f9d602605a2p-205, 0x1.89228b67f9befp-205},
           {-0x1.1cedeca6faf08p-210, -0x1.18ab65d5d9d41p-203, -0x1.98ee9be24aecfp-211},
           {-0x1.4372fdcc439b7p-203, -0x1.ad913963d664dp-205, -0x1.8bef51c1883dcp-205}}}},
    }};
    return cases;
}

// The same sum as it comes out of plain doubles.
int plain_side(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    const Vec3 u = a - d;
    const Vec3 v = b - d;
    const Vec3 w = c - d;
    const Real value = u.z * (v.x * w.y - w.x * v.y) + v.z * (w.x * u.y - u.x * w.y) +
                       w.z * (u.x * v.y - v.x * u.y);
    return value > 0.0 ? 1 : value < 0.0 ? -1 : 0;
}

// The sign has to follow the order of the corners, and stay when everything gets larger or
// smaller by a power of two.
bool holds(const std::array<Vec3, 4>& p, int sign, Real factor)
{
    const Vec3 a = p[0] * factor;
    const Vec3 b = p[1] * factor;
    const Vec3 c = p[2] * factor;
    const Vec3 d = p[3] * factor;
    return side(a, b, c, d) == sign && side(b, c, a, d) == sign && side(b, a, c, d) == -sign &&
           side(c, d, a, b) == sign && side(d, a, b, c) == -sign &&
           exact_side(a, b, c, d) == sign;
}

int parts()
{
    const Exact sum = two_sum(1.0, 1e-20);
    MALLOY_CHECK_TRUE(sum.value == 1.0 && sum.rest == 1e-20);
    const Exact other_way = two_sum(1e-20, 1.0);
    MALLOY_CHECK_TRUE(other_way.value == 1.0 && other_way.rest == 1e-20);
    const Exact difference_of = two_diff(1e-20, 1.0);
    MALLOY_CHECK_TRUE(difference_of.value == -1.0 && difference_of.rest == 1e-20);
    // (2^27 + 1)^2 = 2^54 + 2^28 + 1, one bit too long for a double.
    const Exact product = two_product(134217729.0, 134217729.0);
    MALLOY_CHECK_TRUE(product.value == 18014398777917440.0 && product.rest == 1.0);
    // 1 + 2^-60 - 1 - 2^-61 is 2^-61. Plain doubles make -2^-61 of it.
    Sum<4> left;
    for (const Real x : {1.0, 0x1p-60, -1.0, -0x1p-61})
    {
        left.add(x);
    }
    MALLOY_CHECK_TRUE(left.count == 1 && left.part[0] == 0x1p-61 && left.sign() == 1);
    left.add(-0x1p-61);
    MALLOY_CHECK_TRUE(left.count == 0 && left.sign() == 0);
    return 0;
}

int fractions()
{
    int wrong = 0;
    for (const auto& [sign, at] : hard_cases())
    {
        MALLOY_CHECK_TRUE(holds(at, sign, 1.0));
        wrong += plain_side(at[0], at[1], at[2], at[3]) != sign ? 1 : 0;
    }
    MALLOY_CHECK_TRUE(wrong > 12); // or these would not be hard cases
    return 0;
}

// Coordinates are whole numbers below 2^22, and the three differences that are multiplied
// together stay below 2^63 in all, so the determinant can be had in 64-bit integers, while a
// double only holds 53 of its bits.
int whole_numbers()
{
    std::mt19937_64 dice(5);
    const auto any = [&](std::int64_t from, std::int64_t to) {
        return from +
               static_cast<std::int64_t>(dice() % static_cast<std::uint64_t>(to - from + 1));
    };
    using Place = std::array<std::int64_t, 3>;
    const auto exact = [](const Place& a, const Place& b, const Place& c, const Place& d) {
        std::array<Place, 3> m{a, b, c};
        for (Place& row : m)
        {
            for (std::size_t i = 0; i < 3; ++i)
            {
                row[i] -= d[i];
            }
        }
        const std::int64_t det = m[0][2] * (m[1][0] * m[2][1] - m[2][0] * m[1][1]) +
                                 m[1][2] * (m[2][0] * m[0][1] - m[0][0] * m[2][1]) +
                                 m[2][2] * (m[0][0] * m[1][1] - m[1][0] * m[0][1]);
        return det > 0 ? 1 : det < 0 ? -1 : 0;
    };
    const auto real = [](const Place& p) {
        return Vec3{static_cast<Real>(p[0]), static_cast<Real>(p[1]), static_cast<Real>(p[2])};
    };
    int wrong = 0;
    int flat = 0;
    for (int i = 0; i < 30000; ++i)
    {
        Place a{};
        Place b{};
        Place c{};
        Place d{};
        for (std::size_t k = 0; k < 3; ++k)
        {
            a[k] = any(-100, 100);
        }
        if (i % 3 == 0) // anywhere
        {
            for (std::size_t k = 0; k < 3; ++k)
            {
                b[k] = any(-131072, 131072);
                c[k] = any(-131072, 131072);
                d[k] = any(-131072, 131072);
            }
        }
        else
        {
            // Two steps along x and y whose cross product is 1, as of neighbors in the row of
            // Fibonacci, so that the point over the plane by h gives a determinant of h.
            std::array<std::int64_t, 2> u{1, 0};
            std::array<std::int64_t, 2> v{0, 1};
            for (std::int64_t n = any(20, 26); n > 0; --n)
            {
                (n % 2 == 0 ? u : v)[0] += (n % 2 == 0 ? v : u)[0];
                (n % 2 == 0 ? u : v)[1] += (n % 2 == 0 ? v : u)[1];
            }
            const std::int64_t rise_u = any(-1'000'000, 1'000'000);
            const std::int64_t rise_v = any(-1'000'000, 1'000'000);
            b = {a[0] + u[0], a[1] + u[1], a[2] + rise_u};
            c = {a[0] + v[0], a[1] + v[1], a[2] + rise_v};
            const std::int64_t p = any(-1, 2);
            const std::int64_t q = any(-1, 2);
            d = {a[0] + p * u[0] + q * v[0], a[1] + p * u[1] + q * v[1],
                 a[2] + p * rise_u + q * rise_v + any(-1, 1)};
            // With the steps in y and z, or z and x, the products in the sum are large and
            // have to cancel.
            for (Place* place : {&a, &b, &c, &d})
            {
                std::rotate(place->begin(), place->begin() + i % 3, place->end());
            }
        }
        const int sign = exact(a, b, c, d);
        const std::array<Vec3, 4> at{real(a), real(b), real(c), real(d)};
        MALLOY_CHECK_TRUE(holds(at, sign, 1.0) && holds(at, sign, 0x1p-40));
        if (i % 100 == 0)
        {
            MALLOY_CHECK_TRUE(holds(at, sign, 0x1p-200) && holds(at, sign, 0x1p200));
        }
        flat += sign == 0 ? 1 : 0;
        wrong += plain_side(at[0], at[1], at[2], at[3]) != sign ? 1 : 0;
    }
    MALLOY_CHECK_TRUE(flat > 1000);
    MALLOY_CHECK_TRUE(wrong > 1000); // in plain doubles, so these are hard cases
    return 0;
}

// A tenth has no end in binary, so these coordinates are rounded, and the sum of a few of
// them too: the plain sum is often wrong there.
int rounded_numbers()
{
    // All on the plane x + y + z = 1 as written, and next to it as doubles. On which side is
    // known from the one that moves: d is on the plane of a, b and c when x is a half, and
    // the next double up or down is over or under it.
    const Vec3 a{0.5, 0.25, 0.25};
    const Vec3 b{0.25, 0.5, 0.25};
    const Vec3 c{0.25, 0.25, 0.5};
    int wrong = 0;
    for (const Real far_off : {1.0, 1024.0, 1048576.0, 1073741824.0})
    {
        for (const Real y : {0.125, 0.375, -3.0, 7.5})
        {
            const Real x = far_off;
            const Real z = 1.0 - x - y; // exact: all are whole eighths below 2^31
            const Vec3 on{x, y, z};
            const Vec3 over{x, y, std::nextafter(z, 2e9)};
            const Vec3 under{x, y, std::nextafter(z, -2e9)};
            MALLOY_CHECK_EQ(side(a, b, c, on), 0);
            MALLOY_CHECK_EQ(side(a, b, c, over), -1);
            MALLOY_CHECK_EQ(side(a, b, c, under), 1);
            MALLOY_CHECK_EQ(side(a, c, b, over), 1);
            wrong += plain_side(a, b, c, over) != -1 ? 1 : 0;
            wrong += plain_side(a, b, c, under) != 1 ? 1 : 0;
        }
    }
    MALLOY_CHECK_TRUE(wrong > 0);
    return 0;
}

int limits()
{
    constexpr Real endless = std::numeric_limits<Real>::infinity();
    constexpr Real not_a_number = std::numeric_limits<Real>::quiet_NaN();
    const Vec3 a{0, 0, 0};
    const Vec3 b{1, 0, 0};
    const Vec3 c{0, 1, 0};
    MALLOY_CHECK_EQ(side(a, b, c, Vec3{0, 0, -1}), 1); // clockwise as seen from under it
    MALLOY_CHECK_EQ(side(a, b, c, Vec3{5, 7, 1e-70}), -1);
    MALLOY_CHECK_EQ(side(a, b, c, Vec3{5, 7, 0}), 0);
    MALLOY_CHECK_EQ(side(a, a, a, a), 0);
    for (const Real bad : {endless, -endless, not_a_number, 1e200})
    {
        MALLOY_CHECK_EQ(side(a * bad, b * bad, c * bad, Vec3{0, 0, bad}), 0);
    }
    MALLOY_CHECK_EQ(side(a, b, c, Vec3{0, 0, not_a_number}), 0);
    return 0;
}
} // namespace

int exact_side_tests(); // called by main() in model_tests.cpp

int exact_side_tests()
{
    return parts() != 0 || fractions() != 0 || whole_numbers() != 0 || rounded_numbers() != 0 ||
                   limits() != 0
             ? 1
             : 0;
}
