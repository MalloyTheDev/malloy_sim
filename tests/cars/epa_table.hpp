#pragma once

#include <array>

// Lines of the US Environmental Protection Agency's Data on Cars used for Testing Fuel
// Economy, model years 2003 to 2008, each read at least twice. By EPA's data licence
// its data is in the public domain (https://edg.epa.gov/EPA_Data_License.html). Not
// endorsed by EPA or the makers. The eight cars of real_cars.hpp are not repeated here.
namespace epa
{
struct Line
{
    const char* car;
    double pounds{0};        // equivalent test weight, lb
    double a{0}, b{0}, c{0}; // target road load: lbf, lbf/mph, lbf/mph^2
    double seconds{0};       // from 55 to 45 mph
    double fits{0};          // the weight that the time fits, where the printed one does not
};

// Two weights look like misprints. The 2007 Ram stands there with 3500 lb, where the next
// year's has 5500, and one PT Cruiser with 3615 lb, which is no step of the test
// weights, where 3625 is.
inline constexpr std::array kLines{
    Line{"2008 Ford TAURUS AWD, 3.5 L (213 cu in), L6",
         4000, 44.670, -0.33430, 0.028640, 18.63},
    Line{"2008 Ford ESCAPE FWD, 2.3 L (140 cu in), L4",
         3625, 41.060, -0.19610, 0.033180, 14.72},
    Line{"2008 Chrysler (Jeep) COMPASS 4WD, 2.4 L (144 cu in), AV",
         3625, 59.800, -0.58180, 0.036020, 13.93},
    Line{"2007 Chrysler (Dodge) CALIBER AWD, 2.4 L (146 cu in), AV",
         3625, 55.770, -0.16020, 0.03049, 13.56},
    Line{"2004 Chrysler (Jeep) WRANGLER/TJ 4WD, 2.4 L (148 cu in), M5",
         3625, 50.610, -0.02350, 0.044130, 10.54},
    Line{"2003 Chrysler PT CRUISER, 2.4 L (148 cu in), L4",
         3500, 38.450, -0.33220, 0.032110, 15.92},
    Line{"2003 Chrysler PT CRUISER, 2.4 L (148 cu in), L4",
         3615, 49.550, -0.26960, 0.030370, 15.02, 3625},
    Line{"2007 Chrysler (Dodge) RAM 1500 PICKUP 2WD, 5.7 L (348 cu in), L5",
         3500, 41.180, 0.67330, 0.02749, 17.78, 5500},
    Line{"2008 Chrysler (Dodge) RAM 1500 PICKUP 2WD, 5.7 L (348 cu in), L5",
         5500, 51.380, 0.57150, 0.030580, 16.32},
    Line{"2008 Chrysler (Dodge) CARAVAN 2WD, 3.8 L (231 cu in), L6",
         4750, 35.940, 0.65050, 0.021550, 18.02},
    Line{"2008 Chrysler 300/SRT-8, 5.7 L (348 cu in), L5",
         4500, 42.590, 0.83480, 0.014250, 17.39},
    Line{"2008 Chrysler (Dodge) DAKOTA PICKUP 2WD, 3.7 L (226 cu in), L4",
         4500, 47.550, 0.20390, 0.034410, 14.53},
    Line{"2008 Chrysler (Dodge) RAM 1500 PICKUP 4WD, 4.7 L (287 cu in), L5",
         6000, 56.030, 0.79210, 0.038460, 14.52},
    Line{"2008 Ford (Lincoln) MKZ AWD, 3.0 L (182 cu in), L6",
         3750, 37.400, 0.39900, 0.016930, 17.43},
    Line{"2008 Ford EXPLORER 2WD, 4.0 L (244 cu in), L5",
         5000, 32.130, 0.58090, 0.027330, 17.91},
    Line{"2007 Ford MUSTANG, 4.6 L (280 cu in), L5",
         4000, 41.230, 0.51860, 0.01969, 15.92},
    Line{"2007 Ford ESCAPE HYBRID FWD, 2.3 L (140 cu in) hybrid, AV",
         3875, 23.810, 0.58860, 0.02512, 15.49},
    Line{"2007 Ford (Mercury) MILAN, 2.3 L (140 cu in), L5",
         3625, 32.590, 0.54190, 0.01645, 16.66},
    Line{"2007 Chrysler (Jeep) WRANGLER 4WD, 3.8 L (231 cu in), L4",
         4500, 44.900, 0.52810, 0.04313, 11.67},
    Line{"2006 Ford ESCAPE HYBRID FWD, 2.3 L (140 cu in) hybrid, AV",
         3875, 18.650, 0.54710, 0.026650, 15.97},
    Line{"2006 Ford MUSTANG, 4.0 L (244 cu in), L5",
         3875, 26.740, 0.35490, 0.019630, 19.21},
    Line{"2006 Ford FOCUS FWD, 2.0 L (121 cu in), L4",
         3000, 36.430, 0.19630, 0.018730, 14.94},
    Line{"2005 Ford MUSTANG, 4.0 L (244 cu in), L5",
         3750, 26.630, 0.32100, 0.018940, 19.32},
    Line{"2005 Chrysler (Dodge) NEON/SRT-4/SX 2.0, 2.0 L (122 cu in), L4",
         3000, 31.030, 0.52260, 0.015090, 14.67},
    Line{"2005 Chrysler (Dodge) STRATUS 4-DR, 2.4 L (148 cu in), L4",
         3500, 32.670, 0.17120, 0.018890, 18.36},
    Line{"2005 Chrysler SEBRING 4-DR, 2.7 L (165 cu in), L4",
         3625, 39.480, 0.27230, 0.018220, 17.04},
    Line{"2005 Chrysler CROSSFIRE ROADSTER, 3.2 L (196 cu in), L5",
         3375, 42.280, 0.21760, 0.016940, 16.38},
    Line{"2005 Chrysler CROSSFIRE ROADSTER, 3.2 L (196 cu in), L5",
         3625, 42.280, 0.21760, 0.016941, 17.59},
    Line{"2005 Chrysler (Jeep) LIBERTY/CHEROKEE 4WD, 3.7 L (226 cu in), L4",
         4250, 40.180, 0.34950, 0.032100, 14.31},
    Line{"2005 Chrysler (Jeep) GRAND CHEROKEE 4WD, 5.7 L (348 cu in), L5",
         5000, 53.550, 0.78680, 0.024810, 14.97},
    Line{"2005 Chrysler 300C/SRT-8, 3.5 L (215 cu in), L5",
         4500, 51.640, 0.72810, 0.015310, 16.51},
    Line{"2005 Chrysler PACIFICA 2WD, 3.5 L (215 cu in), L4",
         4750, 47.530, 0.15520, 0.028450, 17.43},
    Line{"2005 Ford F150 PICKUP 2WD, 4.2 L (256 cu in), M5",
         5000, 26.430, 0.64160, 0.032260, 16.68},
    Line{"2005 Ford F150 PICKUP 4WD, 5.4 L (330 cu in), L4",
         6000, 39.110, 0.89740, 0.032420, 16.86},
    Line{"2005 Ford RANGER PICKUP 2WD, 4.0 L (244 cu in), M5",
         3875, 25.900, 0.45520, 0.028860, 14.89},
    Line{"2005 Ford FREESTAR WAGON FWD, 3.9 L (238 cu in), L4",
         4500, 33.450, 0.59570, 0.022260, 17.55},
    Line{"2005 Ford EXPLORER 4WD, 4.6 L (280 cu in), L5",
         5000, 44.500, 0.71240, 0.027250, 15.63},
    Line{"2005 Ford (Lincoln) AVIATOR 4WD, 4.6 L (280 cu in), L5",
         5250, 52.960, 0.47580, 0.028900, 16.33},
    Line{"2004 Ford MUSTANG, 4.6 L (281 cu in), M6",
         4000, 37.630, 0.19980, 0.022160, 18.00},
    Line{"2004 Ford MUSTANG, 3.8 L (231 cu in), M5",
         3375, 21.430, 0.17660, 0.020460, 19.25},
    Line{"2004 Ford ESCAPE 2WD, 3.0 L (182 cu in), L4",
         3625, 29.030, 0.42770, 0.026050, 14.56},
    Line{"2003 Ford (Lincoln) LS, 3.0 L (182 cu in), L5",
         4000, 36.520, 0.42110, 0.015640, 19.17},
    Line{"2003 Ford (Mercury) GRAND MARQUIS, 4.6 L (281 cu in), L4",
         4500, 33.380, 0.58590, 0.016490, 20.08},
    Line{"2003 Ford ESCORT ZX2, 2.0 L (121 cu in), M5",
         2875, 30.860, 0.24530, 0.016940, 15.59},
};
} // namespace epa
