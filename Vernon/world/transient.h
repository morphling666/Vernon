#ifndef VERNON_WORLD_TRANSIENT_H
#define VERNON_WORLD_TRANSIENT_H

namespace vernon::world {

/// Tags an entity that exists only while the program runs, such as an editor helper or content a system regenerates:
/// scene files save neither it nor what it owns (`OwnedBy`), and saving an entity referring to one is an error.
struct Transient {};

} // namespace vernon::world

#endif