#pragma once
#import <Foundation/Foundation.h>
#include "snapshot.hpp"

namespace viewer {
void saveFile(NSURL* url, const Playback&, const Camera&);
Snapshot openFile(NSURL* url);
} // namespace viewer
