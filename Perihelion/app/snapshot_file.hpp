#pragma once
#import <Foundation/Foundation.h>
#include "snapshot.hpp"

namespace viewer {
struct Display;
void saveFile(NSURL* url, const Display&);
void openFile(NSURL* url, Display&);
} // namespace viewer
