// Issue #109 independent read-only survey; not part of MalloySim production code.
// Baseline: exact main HEAD 9f960d0; historical cross-check at 19d68c4.
#include <malloy/scenario/run.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace m=malloy;
using m::scenario::Scenario;
using m::scenario::ScenarioType;
using m::math::Real;

template<class V> Real norm(V v) {
    if constexpr (requires { v.z; }) return std::hypot(v.x,v.y,v.z);
    else return std::hypot(v.x,v.y);
}
template<class V, class F> void each_coordinate(V v, F visit) {
    visit(v.x); visit(v.y);
    if constexpr (requires { v.z; }) visit(v.z);
}
template<class B> bool movable(B const& b) {
    if constexpr(requires { b.inverse_mass(); }) return b.inverse_mass()!=0.;
    else return std::isfinite(b.mass) && b.mass>0.;
}
template<class B> auto integrated_position(B const& b) {
    if constexpr(std::is_same_v<B,m::rigid::RigidBody2D>) return m::rigid::center_of_mass(b);
    else return b.position;
}
template<class W> auto const& state(W const& w) {
    if constexpr(requires { w.bodies(); }) return w.bodies();
    else return w.particles();
}
template<class V> Real max_norm(std::vector<V> const& v) {
    Real a=0; for(auto const& item:v) a=std::max(a,norm(item)); return a;
}
Real initial_accel(m::nbody::NBodyWorld const& w, Scenario const&) { return max_norm(w.compute_accelerations()); }
Real initial_accel(m::nbody::NBody3DWorld const& w, Scenario const&) { return max_norm(w.compute_accelerations()); }
Real initial_accel(m::particles::ParticleWorld const& w, Scenario const&) { return norm(w.particle_settings().gravity); }
Real initial_accel(m::particles::ParticleWorld3D const& w, Scenario const&) { return norm(w.particle_settings().gravity); }
Real initial_accel(m::rigid::RigidWorld const& w, Scenario const&) { return norm(w.settings().gravity); }
Real initial_accel(m::rigid::Rigid3DWorld const& w, Scenario const&) {
    Real a=0;
    for(auto const& b:w.bodies()) if(movable(b)) a=std::max(a,norm(w.settings().gravity+w.settings().force/b.mass));
    return a;
}
Real initial_accel(m::springs::SpringWorld const& w, Scenario const& s) {
    std::vector<m::math::Vec2> forces(w.bodies().size()); m::springs::accumulate_spring_forces(s.spring_network,w.bodies(),forces);
    Real a=0; for(size_t i=0;i<forces.size();++i) a=std::max(a,norm(forces[i]/w.bodies()[i].mass)); return a;
}
Real initial_accel(m::springs::SpringWorld3D const& w, Scenario const& s) {
    std::vector<m::math::Vec3> forces(w.bodies().size()); m::springs::accumulate_spring_forces(s.spring_network3d,w.bodies(),forces);
    Real a=0; for(size_t i=0;i<forces.size();++i) a=std::max(a,norm(forces[i]/w.bodies()[i].mass)); return a;
}
// For a zero initial velocity, magnetic acceleration is zero.
Real initial_accel(m::charges::ChargeWorld const& w, Scenario const&) { return max_norm(w.compute_electric_accelerations()); }
Real initial_accel(m::charges::Charge3DWorld const& w, Scenario const&) { return max_norm(w.compute_electric_accelerations()); }

// ULP toward larger absolute magnitude. The surveyed inputs are finite.
Real ulp(Real x) { auto a=std::abs(x); return std::nextafter(a,std::numeric_limits<Real>::infinity())-a; }
struct Result {
    Real V=0, initial_max_x=0, max_x=0, max_ulp=0, max_guard_fraction=0;
    long long first_trip=-1; bool fallback=false; bool guard_off=false;
};
template<class W> Result measure(W w, Scenario const& s) {
    if(w.validate()!=m::sim_core::StepStatus::Ok) throw std::runtime_error("invalid scenario");
    Result r;
    for(auto const& b:state(w)) if(movable(b)) r.V=std::max(r.V,norm(b.velocity));
    if(r.V==0) {r.V=initial_accel(w,s)*(s.steps*s.simulation.dt);r.fallback=(r.V!=0);}
    r.guard_off=r.V==0;
    auto observe=[&](long long tick) {
        for(auto const& b:state(w)) if(movable(b)) {
            each_coordinate(integrated_position(b),[&](Real x) {
                r.max_x=std::max(r.max_x,std::abs(x));
                r.max_ulp=std::max(r.max_ulp,ulp(x));
                if(!r.guard_off) {
                    const long double guard=std::ldexp(static_cast<long double>(ulp(x)),10)/
                        (static_cast<long double>(r.V)*s.simulation.dt);
                    r.max_guard_fraction=std::max(r.max_guard_fraction,static_cast<Real>(guard));
                    if(guard>1 && r.first_trip<0) r.first_trip=tick;
                }
            });
        }
        if(tick==0) r.initial_max_x=r.max_x;
    };
    observe(0);
    for(int tick=1;tick<=s.steps;++tick) {
        if(!w.step().ok()) throw std::runtime_error("baseline step " + std::to_string(tick) + " failed");
        observe(tick);
    }
    return r;
}
Result dispatch(Scenario const& s) {
    using namespace m::scenario;
    switch(s.type) {
    case ScenarioType::NBody: return measure(make_nbody_world(s),s);
    case ScenarioType::NBody3D: return measure(make_nbody3d_world(s),s);
    case ScenarioType::Particles: return measure(make_particle_world(s),s);
    case ScenarioType::Particles3D: return measure(make_particle3d_world(s),s);
    case ScenarioType::Rigid: return measure(make_rigid_world(s),s);
    case ScenarioType::Rigid3D: return measure(make_rigid3d_world(s),s);
    case ScenarioType::Springs: return measure(make_spring_world(s),s);
    case ScenarioType::Springs3D: return measure(make_spring3d_world(s),s);
    case ScenarioType::Charges: return measure(make_charge_world(s),s);
    case ScenarioType::Charges3D: return measure(make_charge3d_world(s),s);
    }
    throw std::runtime_error("unknown scenario");
}
int main(int argc,char** argv) {
    if(argc!=2) {std::cerr<<"usage: precision_survey <scenario directory>\n";return 2;}
    std::vector<std::filesystem::path> paths;
    for(auto const& entry:std::filesystem::directory_iterator(argv[1])) if(entry.path().extension()==".scn") paths.push_back(entry.path());
    std::sort(paths.begin(),paths.end());
    size_t pass=0,fail=0,trip=0,off=0;
    std::cout<<std::setprecision(17)<<"scenario,steps,initial_max_coordinate,max_coordinate_over_run,V,dt,guard,first_trip_tick,max_fraction_of_limit\n";
    for(auto const& p:paths) {
        auto parsed=m::scenario::parse_scenario_file(p.string());
        if(!parsed.ok){std::cerr<<p.filename().string()<<": "<<parsed.error<<"\n";++fail;continue;}
        try {
            auto const& s=parsed.scenario;
            auto r=dispatch(s);
            std::cout<<p.filename().string()<<","<<s.steps<<","<<r.initial_max_x<<","<<r.max_x<<","<<r.V<<","<<s.simulation.dt<<","
                     <<(r.guard_off?"off":r.fallback?"fallback":"initial_velocity")<<","<<r.first_trip<<","<<r.max_guard_fraction<<"\n";
            ++pass; trip+=r.first_trip>=0; off+=r.guard_off;
        } catch(std::exception const& e){std::cerr<<p.filename().string()<<": "<<e.what()<<"\n";++fail;}
    }
    std::cerr<<"Surveyed "<<paths.size()<<" scenarios, "<<pass<<" completed, "<<fail<<" errors, "<<trip<<" trips, "<<off<<" guard-off.\n";
    return fail?1:0;
}
