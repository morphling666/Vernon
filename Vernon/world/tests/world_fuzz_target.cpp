#include "world_ops.h"

#include <cstdio>
#include <cstdlib>

extern "C" int LLVMFuzzerTestOneInput(const vernon::u8 *data, vernon::usize size) {
    vernon::world::testing::WorldOpRunner runner;
    auto result = runner.run(data, size);
    if (!result) {
        std::fprintf(stderr, "%s\n", result.unwrap_err().c_str());
        std::abort();
    }
    return 0;
}
