#ifndef VERNON_SCENE_SCENE_VIEWPORT_H
#define VERNON_SCENE_SCENE_VIEWPORT_H

#include "render/frame/frame_feature.h"
#include "render/frame/frame_graph.h"
#include "render/texture/texture.h"
#include "scene/scene_render_bridge.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon {

/// Renders a scene's active camera through a frame graph into a display image, in front of a cube-map sky, and picks
/// the object drawn at a pixel. The scene must outlive it.
class SceneViewport {
public:
    /// `extent` is the display's size in pixels; `sky` names the cube map asset shown behind the scene; `extensions`
    /// are added to the frame graph's built-in features.
    static Result<std::unique_ptr<SceneViewport>, std::string>
    create(Scene &scene, std::array<u32, 2> extent, const std::string &sky,
           std::vector<std::shared_ptr<render::FrameFeature>> extensions = {});
    SceneViewport(const SceneViewport &) = delete;
    SceneViewport &operator=(const SceneViewport &) = delete;

    Result<Unit, std::string> resize(std::array<u32, 2> extent);
    /// Applies the scene's changes and renders a frame of the active camera into `display()`.
    Result<Unit, std::string> render();
    /// RGBA8, top row first.
    const render::Texture2D &display() const { return display_; }
    std::array<u32, 2> extent() const;

    /// The object drawn at `pixel`, a column and a row of `display()`, in the last rendered frame; none outside the
    /// display, and before the first frame of the current extent. Waits for that frame.
    Result<Option<Object *>, std::string> pick(std::array<u32, 2> pixel);

    /// Selection and other proxy state reach the frame through the bridge at the next `render`.
    SceneRenderBridge &bridge() { return bridge_; }

    /// Checks the bridge and the frame graph against the tables as last synchronized.
    Result<Unit, std::string> validate() const;

private:
    SceneViewport(Scene &scene, render::TextureCubeMap sky);

    Result<Unit, std::string> createDisplay(std::array<u32, 2> extent);

    Scene &scene_;
    render::TextureCubeMap sky_;
    RenderTables tables_;
    SceneRenderBridge bridge_;
    // Declared after the tables it draws, so that it is destroyed first.
    std::unique_ptr<render::FrameGraph> frame_;
    render::Texture2D display_;
    // Whether the object IDs hold a frame of the current extent.
    bool rendered_{false};
};

} // namespace vernon

#endif
