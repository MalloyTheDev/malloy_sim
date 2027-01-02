#pragma once

// What the tests compare the library with. Nothing here includes or calls it: the laws
// are written again, in another way.
//
// 1. Closed forms, through complex numbers.
// 2. A driver of its own: fourth order Runge-Kutta in small steps, which finds every
//    event (a join in the road, a stop, the speed where power takes over from force,
//    the speed limit) by halving the step that holds it, and puts the event exactly
//    there. So its steps never straddle a jump in the force.

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace oracle
{
inline constexpr double kLbf = 4.4482216152605;
inline constexpr double kLb = 0.45359237;
inline constexpr double kMph = 0.44704;
inline constexpr double kG = 9.80665;

// A car in the letters of the textbook. What the tires can do is mu, in g, and a pedal
// is pd for the drive and pb for the brake.
struct Auto
{
    double m{0}, mt{0};
    double A{0}, B{0}, C{0};
    double Fmax{0}, P{0}, vL{std::numeric_limits<double>::infinity()}, mu{1};
    double pd{0}, pb{0};
    double M() const { return m + mt; }
    double R(double v) const { return A + B * v + C * v * v; }
};

// From a line of EPA's list: lb, lbf, lbf/mph and lbf/mph^2. `share` of the weight is
// turning mass.
inline Auto from_epa(double pounds, double share, double a, double b, double c)
{
    Auto car;
    car.m = pounds * kLb;
    car.mt = share * car.m;
    car.A = a * kLbf;
    car.B = b * kLbf / kMph;
    car.C = c * kLbf / (kMph * kMph);
    return car;
}

// ---- closed forms: M dv/dt = -(a + B v + C v^2), C > 0 ----

struct Trip
{
    double time{0}, distance{0};
};

inline Trip slow(double M, double a, double B, double C, double v0, double v1)
{
    using cd = std::complex<double>;
    const cd q = std::sqrt(cd(4.0 * a * C - B * B));
    const auto arc = [&](double v) { return std::atan((2.0 * C * v + B) / q); };
    Trip t;
    t.time = (2.0 * M / q * (arc(v0) - arc(v1))).real();
    t.distance = M / (2.0 * C) * std::log((a + B * v0 + C * v0 * v0) / (a + B * v1 + C * v1 * v1)) -
                 B / (2.0 * C) * t.time;
    return t;
}

inline double slow_speed(double M, double a, double B, double C, double v0, double t)
{
    using cd = std::complex<double>;
    const cd q = std::sqrt(cd(4.0 * a * C - B * B));
    return ((q * std::tan(std::atan((2.0 * C * v0 + B) / q) - q * t / (2.0 * M)) - B) / (2.0 * C))
        .real();
}

// The root of a function that changes sign once between lo and hi.
template <class F>
double root(const F& f, double lo, double hi)
{
    const bool up = f(hi) > 0;
    for (int i = 0; i < 200; ++i)
    {
        const double mid = 0.5 * (lo + hi);
        ((f(mid) > 0) == up ? hi : lo) = mid;
    }
    return 0.5 * (lo + hi);
}

// ---- the small-step driver ----

struct Hill
{
    double end{0}, angle{0}; // the road up to `end` rises at `angle`
};

struct Ride
{
    double t{0}, s{0}, v{0};
    double drive{0}, road{0}, brake{0}; // J
};

class Driver
{
public:
    // lengths and grades, level outside
    Driver(Auto car, const std::vector<std::pair<double, double>>& road, double g = kG)
        : car_{car}, g_{g}
    {
        const double inf = std::numeric_limits<double>::infinity();
        double end = 0;
        hills_.push_back({0, 0});
        for (const auto& [length, grade] : road)
        {
            hills_.push_back({end += length, std::atan(grade)});
        }
        hills_.push_back({inf, 0});
    }

    Ride ride(double s, double v, double seconds, double h)
    {
        Ride r;
        r.s = s;
        r.v = v;
        // The piece of road: the one after a join, unless the car goes back from it.
        std::size_t k = 0;
        while (r.s >= hills_[k].end && k + 1 < hills_.size())
        {
            ++k;
        }
        if (v < 0 && k > 0 && s == hills_[k - 1].end)
        {
            --k;
        }
        while (r.t < seconds)
        {
            const double angle = hills_[k].angle;
            const double hill = car_.m * g_ * std::sin(angle);
            // What slows or speeds the car by g (mu cos -+ sin), the most its tires can
            // do, is that times M, less what the hill does of it.
            const auto most = [&](double way)
            {
                const double a = g_ * (car_.mu * std::cos(angle) - way * std::sin(angle));
                return std::max(0.0, car_.M() * a + way * hill);
            };
            const double push = std::min(car_.pd * car_.Fmax, most(1));
            double dir = r.v > 0 ? 1 : -1;
            if (r.v == 0)
            {
                const double pull = push - hill;
                if (std::abs(pull) <= car_.A + car_.pb * most(pull > 0 ? -1 : 1))
                {
                    r.t = seconds;
                    break;
                }
                dir = pull > 0 ? 1 : -1;
            }
            const double brake = car_.pb * most(-dir);
            // Above this speed the drive gives constant power, below it constant force.
            const double corner = push > 0 ? car_.pd * car_.P / push : 0;
            const double speed = std::abs(r.v);
            const auto resist = [&](double u)
            { return dir * (car_.R(std::abs(u)) + brake) + hill; };
            const bool strong = speed < corner || (speed == corner && push - resist(r.v) < 0);
            const auto full = [&](double u)
            { return strong ? push : car_.pd * car_.P / std::max(std::abs(u), 1e-300); };
            const bool over = r.v > car_.vL || (r.v == car_.vL && resist(r.v) < 0);
            const bool held = !over && r.v == car_.vL && full(r.v) >= resist(r.v);
            const auto drive = [&](double u)
            { return over ? 0.0 : (held ? resist(car_.vL) : full(u)); };
            const auto f = [&](const Ride& q)
            {
                Ride d;
                const double u = q.v;
                d.s = u;
                d.v = (drive(u) - resist(u)) / car_.M();
                d.drive = drive(u) * u;
                d.road = car_.R(std::abs(u)) * std::abs(u);
                d.brake = brake * std::abs(u);
                return d;
            };
            const auto stepped = [&](double dt)
            {
                const auto plus = [](const Ride& p, const Ride& d, double c)
                {
                    return Ride{p.t, p.s + c * d.s, p.v + c * d.v, p.drive + c * d.drive,
                                p.road + c * d.road, p.brake + c * d.brake};
                };
                const Ride k1 = f(r), k2 = f(plus(r, k1, dt / 2)), k3 = f(plus(r, k2, dt / 2)),
                           k4 = f(plus(r, k3, dt));
                Ride q = plus(plus(plus(plus(r, k1, dt / 6), k2, dt / 3), k3, dt / 3), k4, dt / 6);
                q.t = r.t + dt;
                return q;
            };
            // Which event a step would jump over: 1 stop, 2 power corner, 3 limit,
            // 4 the end of the piece ahead, 5 the one behind.
            const double behind = k > 0 ? hills_[k - 1].end : -1e300;
            const auto event = [&](const Ride& q)
            {
                if (q.v * dir < 0 || (r.v != 0 && q.v == 0))
                {
                    return 1;
                }
                if (strong != (std::abs(q.v) <= corner) && std::abs(q.v) != corner &&
                    speed != corner)
                {
                    return 2;
                }
                if (!held && ((r.v < car_.vL && q.v > car_.vL) ||
                              (r.v > car_.vL && q.v < car_.vL)))
                {
                    return 3;
                }
                if (q.s > hills_[k].end)
                {
                    return 4;
                }
                if (q.s < behind)
                {
                    return 5;
                }
                return 0;
            };
            double dt = std::min(h, seconds - r.t);
            Ride next = stepped(dt);
            int what = event(next);
            if (what != 0)
            {
                double lo = 0, hi = dt;
                for (int i = 0; i < 80; ++i)
                {
                    const double mid = 0.5 * (lo + hi);
                    const int e = event(stepped(mid));
                    (e != 0 ? hi : lo) = mid;
                    what = e != 0 ? e : what;
                }
                next = stepped(hi);
                if (what == 1)
                {
                    next.v = 0;
                }
                if (what == 2)
                {
                    next.v = dir * corner;
                }
                if (what == 3)
                {
                    next.v = car_.vL;
                }
                if (what == 4)
                {
                    next.s = hills_[k++].end;
                }
                if (what == 5)
                {
                    next.s = hills_[--k].end;
                }
            }
            else if (seconds - next.t < 1e-12)
            {
                next.t = seconds;
            }
            r = next;
        }
        return r;
    }

private:
    Auto car_;
    double g_;
    std::vector<Hill> hills_;
};
} // namespace oracle
