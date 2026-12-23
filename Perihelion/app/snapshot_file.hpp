#pragma once
#import <Foundation/Foundation.h>
#include "snapshot.hpp"

namespace viewer {
struct Display;
inline NSString* const lastFlightKey=@"LastFlightPath";
bool fileActionsAllowed(const Display&);
bool flightSnapshot(const Display&);
bool activeFlight(const Display&);
NSURL* saveRecovery(NSURL* root, NSString* token, const Display&);
void saveFile(NSURL* url, const Display&);
void openFile(NSURL* url, Display&, bool allowStudy=false);
} // namespace viewer
