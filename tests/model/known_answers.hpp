#pragma once

// Mass, center and inertia of known shapes, worked out without the library: by formula with 60
// digits or with rational numbers, and again from a mesh written down apart. Meters, kilograms.
// The tensor is about the center of mass along x, y and z (Ixy is minus the integral of xy),
// not the sorted principal moments that the rigid library returns.
namespace model_tests
{
struct KnownBody
{
    const char* name;
    double volume, mass;
    double center[3];
    double ixx, iyy, izz, ixy, ixz, iyz;
};
inline constexpr KnownBody known_bodies[] = {
    // box 1 x 2 x 3 m, wall 0.05, 2700 kg/m3. rho (box - inner box)
    {"hollow box, one material", 1.04100000000000000e+0, 2.81070000000000000e+3, {0.0, 0.0, 0.0}, 4.13838450000000000e+3, 3.21255450000000000e+3, 1.81827450000000000e+3, 0.0, 0.0, 0.0},
    // the same, but the wall behind +z is 2500 kg/m3: 2700 (box - inner box) + (2500 - 2700) lid. The lid
    // is the block between the outer and the inner +z face, w/6 (A + 4 Am + a)
    {"hollow box, two materials", 1.04100000000000000e+0, 2.79216666666666667e+3, {0.0, 0.0, -9.79481286933683519e-3}, 4.09187364077820639e+3, 3.17052655744487306e+3, 1.81099363333333333e+3, 0.0, 0.0, 0.0},
    // radius to the corners 0.5, height 1.2, wall 0.02, 2700 kg/m3. Inner radius r - w / cos(pi/n), inner
    // height h - 2w; S = n r^2 sin(2 pi/n) / 2, J = n r^4 sin(2 pi/n) (2 + cos(2 pi/n)) / 12, Izz = rho J
    // h, Ixx = Iyy = rho (J h / 2 + S h^3 / 12), outer minus inner
    {"hollow cylinder, 6 sides", 9.39734189641092413e-2, 2.53728231203094951e+2, {0.0, 0.0, 0.0}, 6.69199606312613855e+1, 6.69199606312613855e+1, 4.38272533738886849e+1, 0.0, 0.0, 0.0},
    // radius to the corners 0.5, height 1.2, wall 0.02, 2700 kg/m3. Inner radius r - w / cos(pi/n), inner
    // height h - 2w; S = n r^2 sin(2 pi/n) / 2, J = n r^4 sin(2 pi/n) (2 + cos(2 pi/n)) / 12, Izz = rho J
    // h, Ixx = Iyy = rho (J h / 2 + S h^3 / 12), outer minus inner
    {"hollow cylinder, 32 sides", 1.02519976146199139e-1, 2.76803935594737675e+2, {0.0, 0.0, 0.0}, 7.91322020653188678e+1, 7.91322020653188678e+1, 5.64068111542146146e+1, 0.0, 0.0, 0.0},
    // box 2 x 1.5 x 1 at 0; Pull the +z face by 0.8; Size that face about (0.1, 0, 1.3) by (0.5, 0.6, 1);
    // 2700 kg/m3. Box + integral over z of (x1 - x0)(y1 - y0), both straight lines in z
    {"tapered box", 4.48000000000000000e+0, 1.20960000000000000e+4, {6.69642857142857143e-3, 0.0, 2.72321428571428571e-1}, 4.74197721428571429e+3, 6.26210180357142857e+3, 5.62779658928571429e+3, 0.0, -5.68899642857142857e+1, 0.0},
    // box 1 x 0.8 x 0.5, all 12 edges, width 0.06, 2700 kg/m3. With A, B, C the sizes less 2w: V = ABC +
    // 2w(AB + BC + CA) + 2 s sin(pi/(2s)) w^2 (A + B + C) + 8 K w^3, K = 0.16666666666666667 for 1
    {"box with flat edges, 1 step", 3.84592000000000000e-1, 1.03839840000000000e+3, {0.0, 0.0, 0.0}, 7.36130560320000000e+1, 1.03879580832000000e+2, 1.36279948032000000e+2, 0.0, 0.0, 0.0},
    // box 1 x 0.8 x 0.5, all 12 edges, width 0.06, 2700 kg/m3. With A, B, C the sizes less 2w: V = ABC +
    // 2w(AB + BC + CA) + 2 s sin(pi/(2s)) w^2 (A + B + C) + 8 K w^3, K = 0.36785113019775792 for 2
    {"box with round edges, 2 steps", 3.90725381792209117e-1, 1.05495853083896462e+3, {0.0, 0.0, 0.0}, 7.60832786883114657e+1, 1.07172133905782347e+2, 1.40616767408154145e+2, 0.0, 0.0, 0.0},
    // box 1 x 0.8 x 0.5, all 12 edges, width 0.06, 2700 kg/m3. With A, B, C the sizes less 2w: V = ABC +
    // 2w(AB + BC + CA) + 2 s sin(pi/(2s)) w^2 (A + B + C) + 8 K w^3, K = 0.44716878364870322 for 3
    {"box with round edges, 3 steps", 3.92060707658144959e-1, 1.05856391067699139e+3, {0.0, 0.0, 0.0}, 7.66366808520707289e+1, 1.07910972869112804e+2, 1.41588710845837448e+2, 0.0, 0.0, 0.0},
    // box 1 x 0.8 x 0.5, all 12 edges, width 0.06, 2700 kg/m3. With A, B, C the sizes less 2w: V = ABC +
    // 2w(AB + BC + CA) + 2 s sin(pi/(2s)) w^2 (A + B + C) + 8 K w^3, K = 0.47721620247854511 for 4
    {"box with round edges, 4 steps", 3.92541918330985222e-1, 1.05986317949366010e+3, {0.0, 0.0, 0.0}, 7.68370997649453338e+1, 1.08178495864012110e+2, 1.41940518425420485e+2, 0.0, 0.0, 0.0},
    // box 1 x 0.8 x 0.5, all 12 edges, width 0.06, 2700 kg/m3. With A, B, C the sizes less 2w: V = ABC +
    // 2w(AB + BC + CA) + 2 s sin(pi/(2s)) w^2 (A + B + C) + 8 K w^3, K = 0.51106172651980856 for 8
    {"box with round edges, 8 steps", 3.93019287606796466e-1, 1.06115207653835046e+3, {0.0, 0.0, 0.0}, 7.70370817078000542e+1, 1.08445768016965270e+2, 1.42291985681755560e+2, 0.0, 0.0, 0.0},
    // box 1 x 0.8 x 0.5, all 12 edges, width 0.06, 2700 kg/m3. With A, B, C the sizes less 2w: V = ABC +
    // 2w(AB + BC + CA) + 2 s sin(pi/(2s)) w^2 (A + B + C) + 8 K w^3, K = 0.52276455354138233 for 32
    {"box with round edges, 32 steps", 3.93171409948691503e-1, 1.06156280686146706e+3, {0.0, 0.0, 0.0}, 7.71010621111384957e+1, 1.08531354716500945e+2, 1.42404533032257101e+2, 0.0, 0.0, 0.0},
    // box 1.2 x 0.8 x 0.5 at (0.4, 0.1, 0); Size the +z face about (0.4, 0.1, 0.25) by (0.7, 0.5, 1);
    // Mirror on x, keep +x; 2700 kg/m3. Twice the integral over z of x1(z) (y1 - y0)(z)
    {"mirrored half, cut right through", 5.52000000000000000e-1, 1.49040000000000000e+3, {0.0, 1.00000000000000000e-1, -3.56280193236714976e-2}, 8.00585521739130435e+1, 4.53778296173913043e+2, 4.74980544000000000e+2, 0.0, 0.0, 0.0},
    // the same with (0.5, 0.5, 1), so the slanted side passes the middle plane at z = 1/12: below it the
    // halves join, above it a notch stays open
    {"mirrored half, with a notch", 5.12592592592592593e-1, 1.38400000000000000e+3, {0.0, 1.00000000000000000e-1, -4.50385356454720617e-2}, 7.41757090558766859e+1, 3.87677931278098908e+2, 4.09601777777777778e+2, 0.0, 0.0, 0.0},
};

// Shares of the two materials of body 1, kg.
inline constexpr double two_materials_lid = 2.31666666666666667e+2;
inline constexpr double two_materials_rest = 2.56050000000000000e+3;

// A cube with side 1 after each round of Smooth, faces folded along the diagonal that lies
// further out. Inertia is for density 1 and the same about every axis. `corner` is half the
// width left across the body along x. mean_volume takes the mean of both folds of every face.
struct Smoothed
{
    int rounds, faces;
    double volume, inertia, corner, mean_volume;
};
inline constexpr Smoothed smoothed_cube[] = {
    {1, 24, 4.37500000000000000e-1, 3.89781057098765432e-2, 5.00000000000000000e-1, 4.27083333333333333e-1}, // volume 7/16
    {2, 96, 3.50836336530939215e-1, 2.68789712568512842e-2, 4.39236111111111111e-1, 3.50191799210913387e-1}, // volume 16761467/47775744
    {3, 384, 3.33132253703789016e-1, 2.46513550903372668e-2, 4.24587673611111111e-1, 3.33080936029242973e-1}, // volume 2086094932685/6262062317568
    {4, 1536, 3.28933501772790219e-1, 2.41356510423825471e-2, 4.20959472656250000e-1, 3.28926381273132455e-1},
};
} // namespace model_tests
