#include "snapshot_file.hpp"
#include "display.hpp"
#include <stdexcept>

namespace viewer {
void saveFile(NSURL* url, const Display& display) {
    auto contents = display.atlas ? display.atlas->encode() :
                    Snapshot::encode(display.playback,display.camera);
    NSData* bytes = [NSData dataWithBytes:contents.data() length:contents.size()];
    NSError *error = nil;
    if (![bytes writeToURL:url options:NSDataWritingAtomic error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot write this file");
}

void openFile(NSURL* url, Display& display) {
    NSNumber *size = nil;
    NSError *error = nil;
    if (![url getResourceValue:&size forKey:NSURLFileSizeKey error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot read this file");
    if (!size.unsignedLongLongValue || size.unsignedLongLongValue > Snapshot::maxBytes)
        throw std::invalid_argument("Snapshot is empty or larger than 64 MiB.");
    NSData* bytes = [NSData dataWithContentsOfURL:url options:NSDataReadingMappedIfSafe error:&error];
    if (!bytes) throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot read this file");
    const std::string_view contents{static_cast<const char*>(bytes.bytes),bytes.length};
    // Decode completely before replacing either world. Loading a sandbox
    // snapshot keeps the current solar timeline parked, as P would.
    if (contents.starts_with(SolarSnapshot::header) || contents.starts_with(SolarSnapshot::flightHeader) ||
        contents.starts_with(SolarSnapshot::maneuverHeader) || contents.starts_with(SolarSnapshot::launchHeader)) {
        auto loaded=SolarSnapshot::decode(contents);
        display.atlas.emplace(std::move(loaded));
        display.parkedAtlas.reset();
    } else {
        auto loaded=Snapshot::decode(contents);
        if (display.atlas) display.atlas.swap(display.parkedAtlas);
        display.playback=std::move(loaded.playback);
        display.camera=loaded.camera;
    }
    display.hidden=display.help=false;
    display.hovered=Action::none;
}
} // namespace viewer
