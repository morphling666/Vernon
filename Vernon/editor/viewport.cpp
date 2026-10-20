#include "editor/viewport.h"

#include "render/frame/selection_outline.h"

#include <algorithm>
#include <utility>

namespace vernon {

EditorViewport::EditorViewport(Scene &scene, std::unique_ptr<SceneViewport> viewport) : viewport_(std::move(viewport)) {
    utils::EventBundle::connect<Scene::RemoveObject>(
        &scene, this, [this](const Scene::RemoveObject &event) { deselectRemoved(*event.obj); });
}

Result<std::unique_ptr<EditorViewport>, std::string> EditorViewport::create(Scene &scene, std::array<u32, 2> extent,
                                                                            const std::string &sky) {
    auto viewport = SceneViewport::create(scene, extent, sky, {std::make_shared<render::SelectionOutline>()});
    if (!viewport) {
        return Err("editor " + viewport.unwrap_err());
    }
    return Ok(std::unique_ptr<EditorViewport>(new EditorViewport(scene, std::move(viewport).unwrap())));
}

Result<Unit, std::string> EditorViewport::render() {
    viewport_->bridge().setSelection(selection_);
    return viewport_->render();
}

void EditorViewport::setSelection(std::vector<Object *> objects) {
    selection_.clear();
    for (Object *object : objects) {
        addToSelection(object);
    }
}

void EditorViewport::addToSelection(Object *object) {
    selection_.erase(std::remove(selection_.begin(), selection_.end(), object), selection_.end());
    selection_.push_back(object);
}

void EditorViewport::deselectRemoved(const Object &removed) {
    const auto under = [&removed](const Object *object) {
        for (const utils::Transform3f *node = object; node != nullptr; node = node->parent()) {
            if (node == &removed) {
                return true;
            }
        }
        return false;
    };
    selection_.erase(std::remove_if(selection_.begin(), selection_.end(), under), selection_.end());
}

} // namespace vernon
