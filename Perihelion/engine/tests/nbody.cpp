#include "perihelion/binary.hpp"

#include <algorithm>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace perihelion;

namespace {
void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void superposition() {
    // All components differ. Reference evaluates both orders separately in
    // long double, using displacement / r^3 rather than the engine's unit vector.
    const Bodies b{{8e13,{1e7,-2e7,3e7},{}}, {2e13,{4e7,7e7,-2e7},{}},
                   {7e12,{-3e7,5e7,9e7},{}}, {1.1e14,{6e7,-4e7,-8e7},{}}};
    Accelerations reference;
    double scale=0, worst=0;
    for (const auto& target : b) {
        long double x=0,y=0,z=0;
        for (const auto& source : b) {
            if (&target==&source) continue;
            const auto q = source.position-target.position;
            const long double r = std::sqrt(1.L*q.x*q.x + 1.L*q.y*q.y + 1.L*q.z*q.z);
            const auto f = source.mu/(r*r*r);
            x+=f*q.x; y+=f*q.y; z+=f*q.z;
        }
        reference.push_back({double(x),double(y),double(z)});
        scale=std::max(scale,norm(reference.back()));
    }
    std::array ids{0,1,2,3};
    do {
        Bodies reordered;
        for (int id : ids) reordered.push_back(b[id]);
        const auto a=gravity(reordered);
        for (int i=0;i<4;++i) worst=std::max(worst,norm(a[i]-reference[ids[i]]));
    } while (std::next_permutation(ids.begin(),ids.end()));
    std::cout << "Four bodies, 24 permutations, max |da| / max |a| = " << worst/scale << '\n';
    check(worst < 1e-12*scale,"Force comparison failed");
}

double triangle(int steps) {
    constexpr double side=1e8, omega=1e-5, mu=1e14/3;
    constexpr double tau=2*std::numbers::pi, tilt=tau*25/360;
    const double radius=side/std::sqrt(3.);
    auto unit=[](double a) {
        return Vec3{std::cos(a),std::sin(a)*std::cos(tilt),std::sin(a)*std::sin(tilt)};
    };
    Bodies start;
    for (int i=0;i<3;++i) {
        const double a=tau*i/3;
        start.push_back({mu,radius*unit(a),(radius*omega)*unit(a+tau/4)});
    }
    Simulation s(start,tau/(omega*steps));
    double error=0, drift=0;
    for (int k=1;k<=steps;++k) {
        s.step();
        for (int i=0;i<3;++i) {
            const auto exact=radius*unit(tau*(i/3.+double(k)/steps));
            error=std::max(error,norm(s.bodies()[i].position-exact));
        }
        drift=std::max(drift,norm(barycenter(s.bodies()).position));
    }
    std::cout << steps << " steps, max error " << error << " m, relative "
              << error/side << ", max center displacement " << drift << " m\n";
    check(drift<1e-3,"Triangle center drift");
    return error/side;
}
}

int main() try {
    Simulation free({{2,{1,2,3},{-4,5,6}}},.25);
    for (int i=0;i<40;++i) free.step();
    check(free.bodies()[0].position==Vec3{-39,52,63} &&
          free.acceleration()[0]==Vec3{}, "Inertial motion");
    check(gravity({{2,{},{}},{1,{1,0,0},{}},{1,{-1,0,0},{}}})[0]==Vec3{}, "Balanced pulls");
    superposition();
    const double a=triangle(1000), b=triangle(2000), c=triangle(4000);
    check(b < 1e-4,"Triangle error");
    for (double p : {std::log2(a/b),std::log2(b/c)}) {
        std::cout << "Observed order " << p << '\n';
        check(p>1.8 && p<2.2,"Triangle order");
    }
} catch(const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
