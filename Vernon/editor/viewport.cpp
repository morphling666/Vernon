#include "editor/viewport.h"

#include "render/frame/selection_outline.h"

#include <utility>

namespace vernon {

EditorViewport::EditorViewport(std::unique_ptr<SceneViewport> viewport) : viewport_(std::move(viewport)) {}

Result<std::unique_ptr<EditorViewport>, std::string> EditorViewport::create(world::World &world,
                                                                            std::array<u32, 2> extent,
                                                                            const std::string &sky,
                                                                            render::Antialiasing antialiasing) {
    auto viewport =
        SceneViewport::create(world, extent, sky, antialiasing, {std::make_shared<render::SelectionOutline>()});
    if (!viewport) {
        return Err("editor " + viewport.unwrap_err());
    }
    return Ok(std::unique_ptr<EditorViewport>(new EditorViewport(std::move(viewport).unwrap())));
}

} // namespace vernon
