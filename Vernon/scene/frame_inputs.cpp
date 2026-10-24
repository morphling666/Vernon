#include "scene/frame_inputs.h"

#include <string>

namespace vernon {
namespace {

utils::VectorScaleTransform<f64, 3> placement(const SpaceTransform &world_from_local) {
    return utils::nearestVectorScale(world_from_local).expect("a world transform is invertible");
}

} // namespace

Result<utils::RigidTransform<f64, 3>, std::string>
Camera::lookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus, const Eigen::Vector3d &up) {
    constexpr f64 min_norm = 1.0e-9;
    const Eigen::Vector3d back = eye - focus;
    const Eigen::Vector3d right = up.cross(back);
    if (!(back.norm() > min_norm) || !(right.norm() > min_norm * back.norm() * up.norm())) {
        return Err(std::string("a camera needs a focus apart from its eye and an up off its view"));
    }
    Eigen::Matrix3d axes;
    axes.col(2) = back.normalized();
    axes.col(0) = right.normalized();
    axes.col(1) = axes.col(2).cross(axes.col(0));
    auto rotation = utils::Rotation<f64, 3>::from(axes);
    if (!rotation) {
        return Err(std::string("a camera's axes must be finite"));
    }
    auto pose = utils::RigidTransform<f64, 3>::from(std::move(rotation).unwrap(), eye);
    if (!pose) {
        return Err(std::string("a camera's eye must be finite"));
    }
    return Ok(std::move(pose).unwrap());
}

render::FrameView Camera::frameView(f64 aspect) const {
    const utils::VectorScaleTransform<f64, 3> placed = placement(worldFromCamera());
    render::FrameView view;
    view.position = placed.translation();
    view.view.topLeftCorner<3, 3>() = placed.rotation().matrix().transpose().cast<f32>();
    const CameraLens &optics = lens();
    view.projection = render::perspective(static_cast<f32>(optics.vertical_fov), static_cast<f32>(aspect),
                                          static_cast<f32>(optics.z_near), static_cast<f32>(optics.z_far));
    return view;
}

Eigen::Vector3f Sun::direction() const {
    return placement(get<WorldFromLocal>().transform).rotation().matrix().col(2).cast<f32>();
}

Result<render::FrameLighting, std::string>
frameLighting(world::Access<world::Reads<const Sunlight, const WorldFromLocal>> world) {
    render::FrameLighting lighting;
    usize suns = 0;
    world.each<Sun>([&](const Sun &sun) {
        ++suns;
        lighting.direction = sun.direction();
        lighting.radiance = sun.radiance();
    });
    if (suns > 1) {
        return Err("the world has " + std::to_string(suns) + " placed suns, and a frame draws one");
    }
    return Ok(lighting);
}

} // namespace vernon
