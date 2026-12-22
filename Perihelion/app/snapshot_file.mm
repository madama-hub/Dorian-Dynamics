#include "snapshot_file.hpp"
#include <stdexcept>

namespace viewer {
void saveFile(NSURL* url, const Playback& playback, const Camera& camera) {
    auto contents = Snapshot::encode(playback,camera);
    NSData* bytes = [NSData dataWithBytes:contents.data() length:contents.size()];
    NSError *error = nil;
    if (![bytes writeToURL:url options:NSDataWritingAtomic error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot write this file");
}

Snapshot openFile(NSURL* url) {
    NSNumber *size = nil;
    NSError *error = nil;
    if (![url getResourceValue:&size forKey:NSURLFileSizeKey error:&error])
        throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot read this file");
    if (!size.unsignedLongLongValue || size.unsignedLongLongValue > Snapshot::maxBytes)
        throw std::invalid_argument("Snapshot is empty or larger than 64 MiB.");
    NSData* bytes = [NSData dataWithContentsOfURL:url options:NSDataReadingMappedIfSafe error:&error];
    if (!bytes) throw std::runtime_error(error.localizedDescription.UTF8String ?: "Cannot read this file");
    return Snapshot::decode({static_cast<const char*>(bytes.bytes),bytes.length});
}
} // namespace viewer
