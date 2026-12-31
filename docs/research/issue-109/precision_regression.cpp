// Read-only regression probe for proposed #109 guard; no production patch.
// The baseline is expected to exhibit precision-loss defect; a reference
// predicate checks the proposed criterion, not a claim of implementation.
#include <malloy/nbody/nbody.hpp>
#include <malloy/particles/particles.hpp>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace m=malloy;
using m::math::Real;
constexpr Real dt=.001;
constexpr int k=10;
void require(bool b, std::string const& reason) {if(!b) throw std::runtime_error(reason);}
bool same(Real a,Real b) {return std::bit_cast<std::uint64_t>(a)==std::bit_cast<std::uint64_t>(b);}
Real ulp(Real x) {x=std::abs(x); return std::nextafter(x,std::numeric_limits<Real>::infinity())-x;}
bool trips(Real x,Real V,Real h) {
    if(V==0) return false;
    // Wider intermediates for this Linux/GCC reference, not a portable product implementation.
    return std::ldexp(static_cast<long double>(ulp(x)),k)>static_cast<long double>(V)*h;
}

template<class W> auto const& state(W const& w) {
    if constexpr(requires { w.bodies(); }) return w.bodies();
    else return w.particles();
}
template<class B> Real kinetic(B const& b) {
    return .5*b.mass*m::math::dot(b.velocity,b.velocity);
}
template<class W> void free_case(char const* label,W w,Real x0,Real v,bool frozen) {
    auto b0=state(w).front();
    require(w.validate()==m::sim_core::StepStatus::Ok,"baseline validation failed");
    int unchanged=0;
    for(int i=0;i<1000;++i) {
        Real old=state(w).front().position.x;
        require(w.step().ok(),"baseline step failed");
        unchanged+=same(old,state(w).front().position.x);
    }
    auto b=state(w).front();
    Real displacement=b.position.x-x0;
    require(same(kinetic(b0),kinetic(b)) && same(b0.mass*b0.velocity.x,b.mass*b.velocity.x),
        "energy or momentum changed");
    if(frozen) require(same(b.position.x,x0) && unchanged==1000 && trips(x0,std::abs(v),dt),"freeze not reproduced");
    else require(std::abs(displacement-v)<1e-9 && unchanged==0 && !trips(x0,std::abs(v),dt),"origin control failed");
    std::cout<<label<<",x0="<<x0<<",v="<<v<<",displacement="<<displacement<<",unchanged="<<unchanged
        <<",proposed_guard="<<(trips(x0,std::abs(v),dt)?"trip":"pass")<<",diagnostics=conserved\n";
}
int main() {
try {
    std::cout<<std::setprecision(17);
    for(Real sign:{1.,-1.}) for(Real mag:{0.,1e17}) {
        Real x=sign*mag,v=sign;
        m::nbody::Body2D n2; n2.position={x,0}; n2.velocity={v,0};
        m::nbody::Body3D n3; n3.position={x,0,0}; n3.velocity={v,0,0};
        m::particles::Particle2D p2; p2.position={x,0}; p2.velocity={v,0};p2.radius=.5;
        m::particles::Particle3D p3; p3.position={x,0,0};p3.velocity={v,0,0};p3.radius=.5;
        m::particles::ParticleSettings s2; s2.bounds={{x-1000.,-1000.},{x+1000.,1000.}};
        m::particles::ParticleSettings3D s3;s3.bounds={{x-1000.,-1000.,-1000.},{x+1000.,1000.,1000.}};
        free_case("nbody2d",m::nbody::NBodyWorld({dt},{0.,0.},{n2}),x,v,mag>0);
        free_case("nbody3d",m::nbody::NBody3DWorld({dt},{0.,0.},{n3}),x,v,mag>0);
        free_case("particles2d",m::particles::ParticleWorld({dt},s2,{p2}),x,v,mag>0);
        free_case("particles3d",m::particles::ParticleWorld3D({dt},s3,{p3}),x,v,mag>0);
    }
    // Strict inequality and transition between adjacent binary64 binades:
    Real edge=std::ldexp(1.,33);
    Real pre=std::nextafter(edge,0.);
    require(!trips(pre,1.,dt) && trips(edge,1.,dt),"guard boundary wrong");
    require(!trips(pre,1.,std::ldexp(ulp(pre),k)),"equality must pass");
    for(Real sign:{1.,-1.}) {
        m::nbody::Body2D b;b.position={sign*pre,0};b.velocity={sign,0};
        m::nbody::NBodyWorld w({dt},{0.,0.},{b});
        require(w.validate()==m::sim_core::StepStatus::Ok,"crossing was invalid");
        require(w.step().ok(),"baseline crossing step did not succeed");
        require(trips(w.bodies().front().position.x,1.,dt),"guard didn't identify runtime crossing");
        std::cout<<"boundary_crossing,initial="<<sign*pre<<",candidate="<<w.bodies().front().position.x
            <<",baseline_tick="<<w.tick_count()<<",expected_patched_tick=0,proposed_guard=trip\n";
    }
    // The characteristic scale is deliberately global, not a guarantee of
    // resolving every body's individual velocity.
    m::nbody::Body2D fast; fast.velocity={1.,0}; fast.position={0.,0.};
    m::nbody::Body2D slow; slow.velocity={1e-9,0}; slow.position={1e6,0.};
    m::nbody::NBodyWorld mixed({dt},{0.,0.},{fast,slow});
    require(!trips(slow.position.x,1.,dt),"global guard incorrectly trips slow-body control");
    for(int i=0;i<1000;++i) require(mixed.step().ok(),"mixed baseline failed");
    require(same(mixed.bodies()[1].position.x,slow.position.x),"slow-body freeze not reproduced");
    std::cout<<"global_scale_limit,slow_start="<<slow.position.x<<",slow_end="
        <<mixed.bodies()[1].position.x<<",expected_displacement=1e-9,guard_passes=true\n";
    // At rest, scenario fallback V=max |a| * total time. Direct-world V=0
    // intentionally turns the proposed guard off (distinct contract).
    m::particles::Particle2D at_rest; at_rest.position={1e17,0};at_rest.radius=.5;
    m::particles::ParticleSettings gravity;
    gravity.bounds={{1e17-1000.,-1000.},{1e17+1000.,1000.}};gravity.gravity={1.,0.};
    m::particles::ParticleWorld grav({dt},gravity,{at_rest});
    require(grav.validate()==m::sim_core::StepStatus::Ok,"at-rest baseline invalid");
    const Real fallback=1.*(1000*dt);
    require(trips(at_rest.position.x,fallback,dt) && !trips(at_rest.position.x,0.,dt),"fallback control failed");
    std::cout<<"at_rest_fallback,V="<<fallback<<",scenario_guard=trip,direct_world_guard=off\n";
    require(!trips(0.,fallback,dt),"origin at rest false positive");
    // Construct a failure candidate that also consumes a thermal draw. A
    // real guard must roll back the random stream and wall tallies, not just
    // body positions and tick. The unpatched baseline commits these changes.
    {
        m::particles::Particle2D drift, wall;
        drift.position={pre,0.}; drift.velocity={1.,0.}; drift.radius=.1;
        wall.position={0.,9.8995}; wall.velocity={0.,1.}; wall.radius=.1;
        m::particles::ParticleSettings settings;
        settings.bounds={{-1000.,-10.},{edge+1000.,10.}};
        settings.wall_temperature.max_y=2.; settings.seed=123;
        m::particles::ParticleWorld w({dt},settings,{drift,wall});
        require(w.validate()==m::sim_core::StepStatus::Ok,"thermal crossing pre-state invalid");
        auto random_before=w.random_state();
        require(w.step().ok() && trips(w.particles().front().position.x,1.,dt),"thermal crossing not reproduced");
        require(w.random_state()!=random_before && w.wall_impulse().max_y>0. && w.wall_heat().max_y!=0.,
            "thermal side-effect witness did not exercise all rollback state");
        std::cout<<"thermal_rollback2d,baseline_tick="<<w.tick_count()<<",random_before="<<random_before
            <<",random_after="<<w.random_state()<<",impulse="<<w.wall_impulse().max_y<<",heat="<<w.wall_heat().max_y
            <<",expected_patched_state=pre_step_bits\n";
    }
    {
        m::particles::Particle3D drift, wall;
        drift.position={pre,0.,0.}; drift.velocity={1.,0.,0.}; drift.radius=.1;
        wall.position={0.,9.8995,0.}; wall.velocity={0.,1.,0.}; wall.radius=.1;
        m::particles::ParticleSettings3D settings;
        settings.bounds={{-1000.,-10.,-10.},{edge+1000.,10.,10.}};
        settings.wall_temperature.max_y=2.; settings.seed=123;
        m::particles::ParticleWorld3D w({dt},settings,{drift,wall});
        require(w.validate()==m::sim_core::StepStatus::Ok,"thermal crossing pre-state invalid");
        auto random_before=w.random_state();
        require(w.step().ok() && trips(w.particles().front().position.x,1.,dt),"thermal crossing not reproduced");
        require(w.random_state()!=random_before && w.wall_impulse().max_y>0. && w.wall_heat().max_y!=0.,
            "thermal side-effect witness did not exercise all rollback state");
        std::cout<<"thermal_rollback3d,baseline_tick="<<w.tick_count()<<",random_before="<<random_before
            <<",random_after="<<w.random_state()<<",impulse="<<w.wall_impulse().max_y<<",heat="<<w.wall_heat().max_y
            <<",expected_patched_state=pre_step_bits\n";
    }
    std::cout<<"PASS: 16 free-motion controls/reproductions, symmetric runtime boundary crossings, strict-equality boundary, global-scale limitation, acceleration fallback, and thermal RNG/tally rollback witnesses.\n";
} catch(std::exception const& e) {std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}
}
