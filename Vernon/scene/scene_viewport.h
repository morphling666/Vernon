#ifndef VERNON_SCENE_SCENE_VIEWPORT_H
#define VERNON_SCENE_SCENE_VIEWPORT_H

#include "render/frame/frame_feature.h"
#include "render/frame/frame_graph.h"
#include "render/texture/texture.h"
#include "scene/camera.h"
#include "scene/render_tables.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace vernon {

/// Renders a world's renderers from one of its cameras, lit by its sun, through a frame graph into a display image, in
/// front of a cube-map sky, and picks the entity drawn at a pixel. The world must outlive it and derive its proxies
/// (`RenderProxies`).
class SceneViewport {
public:
    /// What a frame reads.
    using Inputs = world::Reads<const CameraLens, const WorldFromLocal, const Sunlight, const MeshResource,
                                const MaterialResource, const DrawnProxy, const UndrawnProxy>;
    using Source = world::Access<Inputs>;

    /// `extent` is the display's size in pixels; `sky` names the cube map asset shown behind the world; `extensions`
    /// are added to the frame graph's built-in features. Renders that must repeat exactly leave `antialiasing` None.
    static Result<std::unique_ptr<SceneViewport>, std::string>
    create(world::World &world, std::array<u32, 2> extent, const std::string &sky,
           render::Antialiasing antialiasing = render::Antialiasing::Temporal,
           std::vector<std::shared_ptr<render::FrameFeature>> extensions = {});
    SceneViewport(const SceneViewport &) = delete;
    SceneViewport &operator=(const SceneViewport &) = delete;

    Result<Unit, std::string> resize(std::array<u32, 2> extent);
    /// Post-processes and fogs the frames rendered from now on; a viewport starts at a fixed EV0 exposure with no
    /// bloom and no fog. The frame graph checks them when it renders.
    void setLook(const render::FramePost &post, const render::FrameFog &fog) {
        post_ = post;
        fog_ = fog;
    }
    /// The scene clock the frames rendered from now on show, which material stage functions animate by; none follows
    /// the seconds since the viewport was created, a value holds it there, as deterministic renders need.
    void setSeconds(Option<f64> seconds) { seconds_ = seconds; }
    /// Applies the changes to its world and renders a frame of `camera`, a placed entity with a `CameraLens`, at the
    /// display's aspect into `display()`.
    Result<Unit, std::string> render(Source source, world::Entity camera);
    /// RGBA8, top row first.
    const render::Texture2D &display() const { return display_; }
    std::array<u32, 2> extent() const;

    /// The entity drawn at `pixel`, a column and a row of `display()`, in the last rendered frame; none outside the
    /// display, and before the first frame of the current extent. Waits for that frame.
    Result<Option<world::Entity>, std::string> pick(std::array<u32, 2> pixel);

    /// Checks the tables, the world and the frame graph against the tables as last synchronized.
    Result<Unit, std::string> validate() const;

    /// The world it renders.
    world::World &world() const { return world_; }

private:
    SceneViewport(world::World &world, render::TextureCubeMap sky);

    Result<Unit, std::string> createDisplay(std::array<u32, 2> extent);

    world::World &world_;
    render::TextureCubeMap sky_;
    render::FramePost post_;
    render::FrameFog fog_;
    std::chrono::steady_clock::time_point created_{std::chrono::steady_clock::now()};
    Option<f64> seconds_;
    RenderTables tables_;
    // Declared after the tables it draws, so that it is destroyed first.
    std::unique_ptr<render::FrameGraph> frame_;
    render::Texture2D display_;
    // Whether the object IDs hold a frame of the current extent.
    bool rendered_{false};
};

} // namespace vernon

#endif
