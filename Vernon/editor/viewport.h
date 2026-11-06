#ifndef VERNON_EDITOR_VIEWPORT_H
#define VERNON_EDITOR_VIEWPORT_H

#include "scene/scene_viewport.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <array>
#include <memory>
#include <string>

namespace vernon {

/// The editor's view of a world: a scene viewport that outlines the `Selected` entities and the entities they own. The
/// world must outlive it.
class EditorViewport {
public:
    /// `extent` is the display's size in pixels; `sky` names the cube map asset shown behind the world. Renders that
    /// must repeat exactly leave `antialiasing` None.
    static Result<std::unique_ptr<EditorViewport>, std::string>
    create(world::World &world, std::array<u32, 2> extent, const std::string &sky,
           render::Antialiasing antialiasing = render::Antialiasing::Temporal);
    EditorViewport(const EditorViewport &) = delete;
    EditorViewport &operator=(const EditorViewport &) = delete;

    Result<Unit, std::string> resize(std::array<u32, 2> extent) { return viewport_->resize(extent); }
    /// Applies the world's changes, the selection included, and renders a frame of `camera` into `display()`.
    Result<Unit, std::string> render(SceneViewport::Source source, world::Entity camera) {
        return viewport_->render(source, camera);
    }
    /// RGBA8, top row first.
    const render::Texture2D &display() const { return viewport_->display(); }
    std::array<u32, 2> extent() const { return viewport_->extent(); }

    /// See `SceneViewport::pick`.
    Result<Option<world::Entity>, std::string> pick(std::array<u32, 2> pixel) { return viewport_->pick(pixel); }

    /// Checks the bridge and the frame graph against the tables as last synchronized.
    Result<Unit, std::string> validate() const { return viewport_->validate(); }

private:
    explicit EditorViewport(std::unique_ptr<SceneViewport> viewport);

    std::unique_ptr<SceneViewport> viewport_;
};

} // namespace vernon

#endif
