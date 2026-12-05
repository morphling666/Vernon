#include "render_scene_ops.h"

#include <cstdio>
#include <cstdlib>

extern "C" int LLVMFuzzerTestOneInput(const vernon::u8 *data, vernon::usize size) {
    vernon::render::testing::RenderSceneOpRunner runner;
    auto result = runner.run(data, size);
    if (!result) {
        std::fprintf(stderr, "%s\n", result.unwrap_err().c_str());
        std::abort();
    }
    return 0;
}
