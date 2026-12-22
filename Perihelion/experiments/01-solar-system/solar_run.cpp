#include "solar.hpp"

#include <charconv>
#include <iomanip>
#include <iostream>
#include <string_view>

using namespace perihelion;
namespace {
// Report invariants in GM-weighted units. G cancels from relative changes.
struct Totals {
    double energy{}, momentumScale{};
    Vec3 momentum, angular;
    Body center;
    explicit Totals(const Bodies& b) : center(barycenter(b)) {
        for (std::size_t i=0; i<b.size(); ++i) {
            const auto& [mu,r,v] = b[i];
            const Vec3 p = mu*v;
            momentum = momentum+p;
            momentumScale += norm(p);
            angular = angular+Vec3{r.y*p.z-r.z*p.y,r.z*p.x-r.x*p.z,r.x*p.y-r.y*p.x};
            energy += .5*mu*(v.x*v.x+v.y*v.y+v.z*v.z);
            for (std::size_t j=0; j<i; ++j)
                energy -= mu*b[j].mu/norm(r-b[j].position);
        }
    }
};
}

int main(int argc, char** argv) {
    const bool baseline = argc==3 && std::string_view(argv[2])=="--baseline";
    if (argc != 2 && !baseline) return 2;
    const auto model = baseline ? solar::Model::baseline : solar::Model::resolved;
    const auto entries = solar::catalogue(model);
    std::string_view input(argv[1]);
    unsigned n{};
    const auto end = input.data()+input.size();
    auto result = std::from_chars(input.data(),end,n);
    if (result.ec!=std::errc{} || result.ptr!=end || !n || n>86400) return 2;
    solar::Run run(n,model);
    const Totals initial(run.state().bodies());
    std::cout << std::setprecision(17)
              << "day,id,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,steps,force_calls,"
                 "energy_rel,angular_rel,momentum_scaled,center_drift_m\n";
    for (unsigned d=0; d<=365; ++d) {
        run.advanceTo(d*n);
        const auto& s = run.state();
        const Totals now(s.bodies());
        const auto drift = now.center.position-initial.center.position-s.time_seconds()*initial.center.velocity;
        for (std::size_t i=0; i<s.bodies().size(); ++i) {
            const auto& [mu,r,v] = s.bodies()[i];
            std::cout << d << ',' << entries[i].id << ','
                      << r.x << ',' << r.y << ',' << r.z << ','
                      << v.x << ',' << v.y << ',' << v.z << ','
                      << s.steps() << ',' << s.steps()+1 << ','
                      << (now.energy-initial.energy)/std::abs(initial.energy) << ','
                      << norm(now.angular-initial.angular)/norm(initial.angular) << ','
                      << norm(now.momentum-initial.momentum)/initial.momentumScale << ','
                      << norm(drift) << '\n';
        }
    }
}
