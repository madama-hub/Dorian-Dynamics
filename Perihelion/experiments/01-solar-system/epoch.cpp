#include "catalogue.hpp"

#include <iomanip>
#include <iostream>
#include <limits>

// Machine-readable inspection of exactly the state the Mac map uses.
int main() {
    const auto bodies=solar::initialState();
    std::cout << "id,horizons_id,name,jd_tdb,origin,frame,gm_m3_s2,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n"
              << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (std::size_t i=0; i<bodies.size(); ++i) {
        const auto& entry=solar::initial[i];
        const auto& [mu,r,v]=bodies[i];
        std::cout << entry.id << ',' << entry.horizonsId << ',' << entry.name << ','
                  << solar::jdTDB << ",0,ICRF," << mu << ','
                  << r.x << ',' << r.y << ',' << r.z << ','
                  << v.x << ',' << v.y << ',' << v.z << '\n';
    }
}
