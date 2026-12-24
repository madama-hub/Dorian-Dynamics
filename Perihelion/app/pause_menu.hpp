#pragma once
#include "display.hpp"

namespace viewer::pauseUI {
enum class Page { home, controls, groups, leave, quit, load };
enum Item { none=-1, resume, back, save, open, controls, groups, leave, quit, accept, previous, next,
            digit=20, command=40 };
enum Function { gear, flaps, lights, sas, guidance, rcs, wheels, gimbal, cut, generator, count };
struct Menu {
    bool open=false;
    Page page=Page::home;
    int selected=resume, pressed=none, bank=0, slot=0;
    std::array<std::array<unsigned,10>,5> banks{};
    unsigned& mask() { return banks[bank][slot]; }
    void show(Page p=Page::home) {
        open=true; page=p; pressed=none;
        selected=p==Page::home?resume:back;
    }
    void cycle(int d) { bank=(bank+d+int(banks.size()))%int(banks.size()); }
};
bool running(const Display&);
void draw(const Menu&,const Display&,NSSize);
int pick(const Menu&,const Display&,NSSize,NSPoint);
int step(const Menu&,const Display&,int);
NSString* label(const Menu&,const Display&);
}
