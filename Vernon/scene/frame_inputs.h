#ifndef VERNON_SCENE_FRAME_INPUTS_H
#define VERNON_SCENE_FRAME_INPUTS_H

#include "render/frame/frame_inputs.h"
#include "render/frame/frame_view.h"
#include "scene/render_components.h"
#include "scene/transform_hierarchy.h"
#include "world/trait.h"

namespace vernon {

/// A placed camera: an entity with a `CameraLens` and a `WorldFromLocal`.
class Camera : public world::Aspect<Camera, const CameraLens, const WorldFromLocal> {
public:
    using Aspect::Aspect;

    /// The pose of a camera at `eye` looking at `focus`, with `up` toward the image's top row; an error when `eye` is
    /// `focus` or `up` lies along the view.
    static Result<utils::RigidTransform<f64, 3>, std::string>
    lookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus, const Eigen::Vector3d &up);

    const CameraLens &lens() const { return get<CameraLens>(); }
    const SpaceTransform &worldFromCamera() const { return get<WorldFromLocal>().transform; }
    /// The view for an image `aspect` times as wide as it is high.
    render::FrameView frameView(f64 aspect) const;
};

/// The direction and radiance of the world's placed `Sunlight`; none leaves the frame without a sun, and more than one
/// is an error.
Result<render::FrameLighting, std::string> frameLighting(world::World &world);

} // namespace vernon

#endif
