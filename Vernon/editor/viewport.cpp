#include "editor/viewport.h"

#include "render/frame/selection_outline.h"

#include <algorithm>
#include <utility>

namespace vernon {

EditorViewport::EditorViewport(world::World &world, std::unique_ptr<SceneViewport> viewport)
    : world_(world), viewport_(std::move(viewport)) {}

Result<std::unique_ptr<EditorViewport>, std::string>
EditorViewport::create(world::World &world, std::array<u32, 2> extent, const std::string &sky) {
    auto viewport = SceneViewport::create(world, extent, sky, {std::make_shared<render::SelectionOutline>()});
    if (!viewport) {
        return Err("editor " + viewport.unwrap_err());
    }
    return Ok(std::unique_ptr<EditorViewport>(new EditorViewport(world, std::move(viewport).unwrap())));
}

std::vector<world::Entity> EditorViewport::selection() const {
    std::vector<world::Entity> alive;
    std::copy_if(selection_.begin(), selection_.end(), std::back_inserter(alive),
                 [this](world::Entity entity) { return world_.alive(entity); });
    return alive;
}

void EditorViewport::setSelection(const std::vector<world::Entity> &entities) {
    for (const world::Entity entity : selection_) {
        if (world_.alive(entity) && world_.has<Selected>(entity)) {
            world_.remove<Selected>(entity).expect("the tag is there");
        }
    }
    selection_.clear();
    for (const world::Entity entity : entities) {
        addToSelection(entity);
    }
}

void EditorViewport::addToSelection(world::Entity entity) {
    if (!world_.alive(entity)) {
        return;
    }
    const auto found = std::find(selection_.begin(), selection_.end(), entity);
    if (found != selection_.end()) {
        selection_.erase(found);
    } else {
        world_.set(entity, Selected{}).expect("a living entity takes a tag");
    }
    selection_.push_back(entity);
}

} // namespace vernon
