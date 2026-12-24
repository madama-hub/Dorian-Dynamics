#pragma once

#include "ascent.hpp"
#include "entry.hpp"
#include "ground.hpp"
#include "state_io.hpp"

namespace solar::flightState {
// The enclosing record supplies the type, version, rocket and terrain model.
// Active flights always open paused. Simulation clocks retain fractional time.
void write(StateWriter&,const Ascent&);
void write(StateWriter&,const Ground&);
void write(StateWriter&,const EntryFlight&);
Ascent readAscent(StateReader&,const Rocket&,bool modern=true,bool flexible=true,bool stack=true,
                  bool sloshing=true,bool recoverable=true,bool parts=true,bool systems=true);
Ground readGround(StateReader&);
EntryFlight readEntry(StateReader&,bool flexible=true,bool rotating=true,bool systems=true);
} // namespace solar::flightState
