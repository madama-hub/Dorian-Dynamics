#include "catalogue.hpp"

#include <iomanip>
#include <iostream>
#include <limits>
#include <string_view>

// Machine-readable inspection of exactly the state the Mac map uses.
int main(int argc, char** argv) {
    const bool baseline = argc==2 && std::string_view(argv[1])=="--baseline";
    if (argc!=1 && !baseline) return 2;
    const auto model = baseline ? solar::Model::baseline : solar::Model::resolved;
    const auto entries = solar::catalogue(model);
    const auto bodies = solar::initialState(model);
    std::cout << "id,horizons_id,name,jd_tdb,origin,frame,gm_m3_s2,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s\n"
              << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (std::size_t i=0; i<bodies.size(); ++i) {
        const auto& entry=entries[i];
        const auto& [mu,r,v]=bodies[i];
        std::cout << entry.id << ',' << entry.horizonsId << ',' << entry.name << ','
                  << solar::jdTDB << ",0,ICRF," << mu << ','
                  << r.x << ',' << r.y << ',' << r.z << ','
                  << v.x << ',' << v.y << ',' << v.z << '\n';
    }
}
