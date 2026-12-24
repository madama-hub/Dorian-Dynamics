#include "snapshot_file.hpp"
#include "display.hpp"
#include "checkpoint.hpp"
#include <stdexcept>

namespace viewer {
bool fileActionsAllowed(const Display& d) {
    return !d.preview && (!d.atlas || !(d.atlas->draft || d.atlas->plan || d.atlas->exploring));
}

bool flightSnapshot(const Display& d) {
    return d.atlas && !d.atlas->assembling() &&
           (d.atlas->plane || d.atlas->ground || d.atlas->mission() || d.atlas->station || !d.atlas->fleet.empty() || d.atlas->time.run().flight());
}

// A named save can capture a vehicle on the pad. Automatic recovery is
// reserved for flights in progress, including those paused by the pilot.
bool activeFlight(const Display& d) {
    if (!fileActionsAllowed(d) || !d.atlas) return false;
    const auto& a=*d.atlas;
    if (a.station || !a.fleet.empty()) return true;
    if (a.plane) return a.plane->phase!=solar::PlaneFlight::Phase::ready && !a.plane->done();
    if (a.entry) return a.entry->phase!=solar::EntryFlight::Phase::ready && !a.entry->done();
    if (a.ascent) return a.ascent->phase!=solar::Ascent::Phase::ready && (!a.ascent->done() || a.debrisRunning());
    if (a.orbital) return !a.orbital->time.run().flight()->landed();
    if (a.ground) return a.ground->phase==solar::Ground::Phase::flying;
    return a.time.run().inFlight() && !a.time.run().flight()->landed();
}

// Keep the autosave slot separate from every user-selected URL. Only a
// valid UUID can select a previous slot, always inside Application Support.
NSURL* saveRecovery(NSURL* root, NSString* token, const Display& display) {
    if (!activeFlight(display)) return nil;
    NSUUID* identifier=token?[[NSUUID alloc] initWithUUIDString:token]:nil;
    if (!identifier) identifier=NSUUID.UUID;
    auto dir=[root URLByAppendingPathComponent:@"com.doriandynamics.perihelion" isDirectory:YES];
    NSError* error=nil;
    if (!dir || ![NSFileManager.defaultManager createDirectoryAtURL:dir withIntermediateDirectories:YES
                                                attributes:nil error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot create the recovery folder.");
    auto url=[dir URLByAppendingPathComponent:[identifier.UUIDString stringByAppendingPathExtension:@"perihelion"]];
    // A design may be open on top of a live mission. Cancel only in the
    // recovery copy so a failed quit leaves the actual draft untouched.
    if (display.atlas->assembling()) {
        Display parked;
        parked.atlas=display.atlas;
        parked.perform(Action::buildCancel);
        saveFile(url,parked);
    } else saveFile(url,display);
    return url;
}

void saveFile(NSURL* url, const Display& display) {
    if (display.preview) throw std::invalid_argument("Finish the preview before saving.");
    const auto& a=display.atlas;
    auto contents = !a ? Snapshot::encode(display.playback,display.camera) :
                    a->airframe ? checkpoint::encodePlane(*a->airframe) :
                    a->blueprint ? checkpoint::encodeRocket(*a->blueprint) : checkpoint::encode(*a);
    NSData* bytes = [NSData dataWithBytes:contents.data() length:contents.size()];
    NSError *error = nil;
    if (![bytes writeToURL:url options:NSDataWritingAtomic error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot write this file");
}

void openFile(NSURL* url, Display& display, bool allowStudy) {
    NSNumber *size = nil;
    NSError *error = nil;
    if (![url getResourceValue:&size forKey:NSURLFileSizeKey error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot read this file");
    if (!size.unsignedLongLongValue || size.unsignedLongLongValue > checkpoint::maxBytes)
        throw std::invalid_argument("This file is empty or exceeds the save size limit.");
    NSData* bytes = [NSData dataWithContentsOfURL:url options:NSDataReadingMappedIfSafe error:&error];
    if (!bytes) throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot read this file");
    const std::string_view contents{static_cast<const char*>(bytes.bytes),bytes.length};
    // Historical mission fixtures opt in to loading a separate study.
    const bool rocket=contents.starts_with(checkpoint::rocketHeader) || contents.starts_with(checkpoint::legacyRocketHeader)
                      || contents.starts_with(checkpoint::v2RocketHeader);
    const bool aircraft=contents.starts_with(checkpoint::planeHeader);
    if (rocket || aircraft) {
        if (display.preview || (display.atlas && (display.atlas->draft || display.atlas->plan || display.atlas->exploring)))
            throw std::invalid_argument("Finish the preview before opening a design.");
        if (display.atlas && ((aircraft && (display.atlas->mission() || display.atlas->ground)) ||
            (rocket && display.atlas->plane)))
            throw std::invalid_argument("Return to the space center before changing hangars.");
        solar::Aircraft plane;
        solar::Rocket stack;
        if (aircraft) plane=checkpoint::decodePlane(contents);
        else stack=checkpoint::decodeRocket(contents);
        if (!display.atlas) display.perform(Action::atlas);
        auto& a=*display.atlas;
        if (!a.assembling()) a.parkedChase=a.chase;
        a.controlOpen=false;
        a.airframe.reset();
        a.blueprint.reset();
        a.layout.reset();
        a.testingControls=false;
        if (aircraft) {
            a.airframe=plane;
            a.chase={-.68,.31,1,0};
        } else {
            a.blueprint=std::move(stack);
            a.selectedStage=0;
            a.chase={};
        }
        a.cinematic=a.flightMap=false;
    } else if (contents.starts_with(checkpoint::header) || contents.starts_with(checkpoint::legacyHeader)
               || contents.starts_with(checkpoint::v9Header) || contents.starts_with(checkpoint::v10Header)
               || contents.starts_with(checkpoint::v11Header) || contents.starts_with(checkpoint::v12Header)
               || contents.starts_with(checkpoint::v13Header) || contents.starts_with(checkpoint::v14Header)
               || contents.starts_with(checkpoint::v15Header) || contents.starts_with(checkpoint::v16Header)
               || contents.starts_with(checkpoint::v17Header) || contents.starts_with(checkpoint::v18Header)
               || contents.starts_with(checkpoint::v19Header)
               || contents.starts_with(checkpoint::v20Header)) {
        auto loaded=checkpoint::decode(contents);
        display.atlas.emplace(std::move(loaded));
        display.parkedAtlas.reset();
    } else if (contents.starts_with(SolarSnapshot::header) || contents.starts_with(SolarSnapshot::flightHeader) ||
        contents.starts_with(SolarSnapshot::maneuverHeader) || contents.starts_with(SolarSnapshot::launchHeader) ||
               contents.starts_with(SolarSnapshot::pulseHeader)) {
        auto loaded=SolarSnapshot::decode(contents);
        display.atlas.emplace(std::move(loaded));
        display.parkedAtlas.reset();
    } else {
        if (!allowStudy) throw std::invalid_argument("This file is a separate gravity study. Open a Solar System flight or vehicle design.");
        auto loaded=Snapshot::decode(contents);
        if (display.atlas) display.atlas.swap(display.parkedAtlas);
        display.playback=std::move(loaded.playback);
        display.camera=loaded.camera;
    }
    display.hidden=display.help=false;
    display.preview.reset();
    display.insertion.reset();
    display.hovered=Action::none;
}
} // namespace viewer
