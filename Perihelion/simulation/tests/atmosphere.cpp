#include "atmosphere.hpp"
#include <iostream>
#include <stdexcept>
#include <limits>

using namespace solar::atmosphere;
static void check(bool yes,const char* why) {
    if (!yes) throw std::runtime_error(why);
}

int main() {
    // Independent rounded SI columns at geometric altitude from
    // https://www.pdas.com/atmosTable1SI.html (US Standard Atmosphere 1976).
    struct Point { double z,p,rho,sound; };
    constexpr Point reference[]{
        {0,101325,1.225,340.3}, {10000,26500,.4135,299.5}, {20000,5529,.08891,295.1},
        {30000,1197,.01841,301.7}, {40000,287.1,.003995,317.2},
        {50000,79.77,.001027,329.8}, {60000,21.96,.0003096,315.1},
        {70000,5.220,.00008281,297.1}, {80000,1.052,.00001845,282.5},
        {86000,.3732,.000006955,274.1}
    };
    double ep=0,er=0,ea=0;
    for (auto [z,p,rho,sound]:reference) {
        const auto air=sample(z);
        ep=std::max(ep,std::abs(air.pressure/p-1));
        er=std::max(er,std::abs(air.density/rho-1));
        ea=std::max(ea,std::abs(air.soundSpeed-sound));
    }
    std::cout << "Maximum relative pressure and density errors " << ep << " " << er
              << ", peak sound speed difference " << ea << " m/s\n";
    check(ep<.0006 && er<.0006 && ea<.06,"Standard atmosphere mismatch");
    for(double h:heights) {
        const double z=referenceRadius*h/(referenceRadius-h);
        auto a=sample(z-.001),b=sample(z+.001);
        check(std::abs(a.pressure/b.pressure-1)<5.e-7 &&
              std::abs(a.density/b.density-1)<5.e-7 &&
              std::abs(a.temperature-b.temperature)<2.e-5,"Discontinuity across layer boundary");
    }
    check(std::abs(pressure(0,100)-6125)<1e-9 && sample(-10).density==seaLevel &&
          density(150000)==0 && pressure(150000,8000)==0 &&
          density(std::numeric_limits<double>::infinity())==0,"Atmospheric limits");
    check(dragFactor(.5)==1 && dragFactor(1)>dragFactor(2) &&
          dragFactor(1.08)>dragFactor(1) && dragFactor(10)>1,"Wave drag curve");
    // Finite differences in geometric altitude should approach -rho*g(z).
    const auto residual=[](double dz) {
        constexpr double z=5000;
        const double g=9.80665*std::pow(referenceRadius/(referenceRadius+z),2);
        return std::abs((sample(z+dz).pressure-sample(z-dz).pressure)/(2*dz)+density(z)*g);
    };
    std::cout << "Hydrostatic residual at 5 km, 200 m and 100 m half-widths "
              << residual(200) << " " << residual(100) << " Pa/m\n";
    check(residual(100)<.3*residual(200),"Hydrostatic balance did not converge");
}
