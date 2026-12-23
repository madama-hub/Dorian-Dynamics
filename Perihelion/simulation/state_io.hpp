#pragma once

#include "perihelion/binary.hpp"

#include <bit>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace solar {
// Explicit LE64 fields, independent of padding, native integer width and ABI.
// A number retains every binary64 bit including the sign of zero.
struct StateWriter {
    std::string bytes;
    void word(std::uint64_t v) {
        for (int i=0;i<8;++i) bytes.push_back(char((v>>(i*8))&255));
    }
    void number(double x) {
        if (!std::isfinite(x)) throw std::invalid_argument("Cannot save a non-finite value.");
        word(std::bit_cast<std::uint64_t>(x));
    }
    void flag(bool x) { word(x?1:0); }
    void vector(perihelion::Vec3 p) { number(p.x); number(p.y); number(p.z); }
    void block(std::string_view blob) { word(blob.size()); bytes.append(blob); }
};

struct StateReader {
    std::string_view bytes;
    std::uint64_t word() {
        if (bytes.size()<8) throw std::invalid_argument("Incomplete flight or rocket file.");
        std::uint64_t value=0;
        for (int i=0;i<8;++i) value|=std::uint64_t(static_cast<unsigned char>(bytes[i]))<<(8*i);
        bytes.remove_prefix(8);
        return value;
    }
    int integer(int lo,int hi) {
        const auto n=word();
        if (lo<0 || hi<lo || n<std::uint64_t(lo) || n>std::uint64_t(hi))
            throw std::invalid_argument("Value outside the supported range in the save file.");
        return int(n);
    }
    double number() {
        const auto x=std::bit_cast<double>(word());
        if (!std::isfinite(x)) throw std::invalid_argument("Invalid number in the save file.");
        return x;
    }
    bool flag() { return integer(0,1)!=0; }
    perihelion::Vec3 vector() { return {number(),number(),number()}; }
    std::string_view block(std::size_t limit) {
        const auto n=word();
        if (n>limit || n>bytes.size()) throw std::invalid_argument("Invalid save record length.");
        auto result=bytes.substr(0,n);
        bytes.remove_prefix(n);
        return result;
    }
    void finish() const {
        if (!bytes.empty()) throw std::invalid_argument("Unexpected data at the end of the file.");
    }
};
} // namespace solar
