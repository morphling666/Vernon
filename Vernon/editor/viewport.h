#ifndef VERNON_EDITOR_VIEWPORT_H
#define VERNON_EDITOR_VIEWPORT_H

#include "scene/scene_viewport.h"
#include "utils/event.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon {

/// The editor's view of a scene: a scene viewport that outlines the selected objects. The scene must outlive it.
class EditorViewport : public utils::EventBundle {
public:
    /// `extent` is the display's size in pixels; `sky` names the cube map asset shown behind the scene.
    static Result<std::unique_ptr<EditorViewport>, std::string> create(Scene &scene, std::array<u32, 2> extent,
                                                                       const std::string &sky);
    EditorViewport(const EditorViewport &) = delete;
    EditorViewport &operator=(const EditorViewport &) = delete;

    Result<Unit, std::string> resize(std::array<u32, 2> extent) { return viewport_->resize(extent); }
    /// Applies the scene's changes and the selection, and renders a frame of the active camera into `display()`.
    Result<Unit, std::string> render();
    /// RGBA8, top row first.
    const render::Texture2D &display() const { return viewport_->display(); }
    std::array<u32, 2> extent() const { return viewport_->extent(); }

    /// See `SceneViewport::pick`.
    Result<Option<Object *>, std::string> pick(std::array<u32, 2> pixel) { return viewport_->pick(pixel); }

    /// The selected objects, the last selected last. An object removed from the scene leaves the selection with its
    /// descendants.
    const std::vector<Object *> &selection() const { return selection_; }
    void setSelection(std::vector<Object *> objects);
    /// Appends `object`, or moves it to the end if it is selected already.
    void addToSelection(Object *object);

    /// Checks the bridge and the frame graph against the tables as last synchronized.
    Result<Unit, std::string> validate() const { return viewport_->validate(); }

private:
    EditorViewport(Scene &scene, std::unique_ptr<SceneViewport> viewport);

    void deselectRemoved(const Object &removed);

    std::unique_ptr<SceneViewport> viewport_;
    std::vector<Object *> selection_;
};

} // namespace vernon

#endif
