#pragma once

#include "state_io.hpp"
#include <numbers>
#include <vector>

namespace solar {
// Stable file IDs. Each group represents the original and its symmetry copies.
enum class PartKind { fin,booster,dropTank,wing,jet,pod };
inline constexpr int maxAttachments=32;

struct Attachment {
    PartKind kind=PartKind::fin;
    int stage=0;
    double station=.5,angle=0,offset=0; // axial fraction, radians, meters
    int copies=1;
    bool operator==(const Attachment&) const = default;
};

// Fully loaded mass in kg per physical copy, including the fuel below.
inline constexpr double partMass(PartKind kind) {
    switch (kind) {
        case PartKind::fin: return 150;
        case PartKind::booster: return 20000;
        case PartKind::dropTank: return 17500;
        case PartKind::wing: return 130;
        case PartKind::jet: return 240;
        case PartKind::pod: return 210;
    }
    return 0;
}
inline constexpr double partFuel(PartKind kind) {
    switch (kind) {
        case PartKind::booster: return 18000;
        case PartKind::dropTank: return 16000;
        case PartKind::pod: return 170;
        default: return 0;
    }
}
inline constexpr double partThrust(PartKind kind) {
    return kind==PartKind::booster?450000.:kind==PartKind::jet?6000.:0.;
}

// A stage count of zero denotes the airplane's single mounting frame.
inline bool validAttachments(const std::vector<Attachment>& parts,int stages) {
    if (parts.size()>maxAttachments) return false;
    for (const auto& a:parts) {
        if (!(a.station>=0 && a.station<=1 && a.angle>=-std::numbers::pi &&
              a.angle<=std::numbers::pi && a.offset>=0 && a.offset<=6)) return false;
        if (stages) {
            if (a.kind<PartKind::fin || a.kind>PartKind::dropTank ||
                a.stage<0 || a.stage>=stages ||
                !(a.copies==1 || a.copies==2 || a.copies==3 || a.copies==4 ||
                  a.copies==6 || a.copies==8)) return false;
        } else if (a.kind<PartKind::wing || a.kind>PartKind::pod || a.stage!=0 ||
                   (a.copies!=1 && a.copies!=2)) return false;
    }
    return true;
}

inline void writeAttachments(StateWriter& out,const std::vector<Attachment>& parts) {
    out.word(parts.size());
    for (const auto& a:parts) {
        out.word(int(a.kind)); out.word(a.stage);
        out.number(a.station); out.number(a.angle); out.number(a.offset);
        out.word(a.copies);
    }
}

inline std::vector<Attachment> readAttachments(StateReader& in,int stages) {
    std::vector<Attachment> parts(in.integer(0,maxAttachments));
    for (auto& a:parts) {
        a.kind=PartKind(in.integer(0,int(PartKind::pod))); a.stage=in.integer(0,3);
        a.station=in.number(); a.angle=in.number(); a.offset=in.number();
        a.copies=in.integer(1,8);
    }
    if (!validAttachments(parts,stages)) throw std::invalid_argument("Invalid mounted part.");
    return parts;
}
} // namespace solar
