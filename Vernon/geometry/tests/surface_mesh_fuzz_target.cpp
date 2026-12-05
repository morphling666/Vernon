#include "surface_mesh_ops.h"

#include <cstddef>
#include <cstdint>

/// Fuzz target: interprets random bytes as a sequence of recorded SurfaceMesh local and bulk edits, checking the
/// invariants, the returned moves and remaps, and undo/redo after each one. Runs under libFuzzer with ASAN enabled
/// (-fsanitize=fuzzer,address).
extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    if (!vernon::geometry::surface_mesh_ops::run(data, size)) {
        __builtin_trap();
    }
    return 0;
}
