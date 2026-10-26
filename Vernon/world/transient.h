#ifndef VERNON_WORLD_TRANSIENT_H
#define VERNON_WORLD_TRANSIENT_H

namespace vernon::world {

/// Tags an entity that exists only while the program runs, such as an editor helper or content a system regenerates:
/// scene files do not save it, and saving an entity referring to it is an error.
struct Transient {};

} // namespace vernon::world

#endif