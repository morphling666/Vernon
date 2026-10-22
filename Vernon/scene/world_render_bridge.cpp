#include "scene/world_render_bridge.h"

#include "render/frame/frame_view.h"
#include "world/owned_by.h"

#include <string>

namespace vernon {
namespace {

using world::Entity;

utils::VectorScaleTransform<f64, 3> placement(const SpaceTransform &world_from_local) {
    return utils::nearestVectorScale(world_from_local).expect("a world transform is invertible");
}

// Lossy for a shear, which a proxy's rotation and scale cannot hold.
render::ProxyTransform proxyTransform(const SpaceTransform &transform) {
    const utils::VectorScaleTransform<f64, 3> placed = placement(transform);
    render::ProxyTransform proxy;
    proxy.translation = placed.translation();
    proxy.rotation = Eigen::Quaternionf(placed.rotation().matrix().cast<f32>()).normalized();
    proxy.scale = placed.scale().cast<f32>();
    return proxy;
}

} // namespace

WorldRenderBridge::WorldRenderBridge(world::World &world, RenderTables &tables)
    : world_(world), tables_(tables), renderers_(world.cursor<MeshRenderer>()),
      transforms_(world.cursor<WorldFromLocal>()) {}

WorldRenderBridge::~WorldRenderBridge() {
    for (const Entity entity : drawn_) {
        tables_.remove(item(entity));
    }
}

void WorldRenderBridge::collect() {
    const world::Changes renderers = world_.changes(renderers_);
    for (const Entity entity : renderers.removed) {
        if (drawn_.erase(entity) != 0) {
            tables_.remove(item(entity));
        }
    }
    for (const auto *list : {&renderers.added, &renderers.changed}) {
        for (const Entity entity : *list) {
            if (!world_.has<MeshRenderer>(entity)) {
                continue;
            }
            if (drawn_.insert(entity).second) {
                tables_.add(item(entity));
            } else {
                tables_.markMaterials(item(entity));
            }
        }
    }
    const world::Changes transforms = world_.changes(transforms_);
    for (const auto *list : {&transforms.removed, &transforms.added, &transforms.changed}) {
        for (const Entity entity : *list) {
            if (drawn_.count(entity) != 0) {
                tables_.markMoved(item(entity));
            }
        }
    }
}

Option<render::RenderProxyHandle> WorldRenderBridge::proxy(Entity entity) const { return tables_.proxy(item(entity)); }

Option<Entity> WorldRenderBridge::entityAt(u32 object_id) const {
    const Option<RenderTables::Item> drawn = tables_.itemAt(object_id);
    if (!drawn || drawn->source != this) {
        return std::nullopt;
    }
    return entityOf(drawn->id);
}

MeshHandle WorldRenderBridge::mesh(u64 item) const {
    const Entity entity = entityOf(item);
    if (!world_.has<WorldFromLocal>(entity)) {
        return {};
    }
    return world_.get<MeshRenderer>(entity)->get().mesh;
}

const SlotMaterials &WorldRenderBridge::materials(u64 item) const {
    return world_.get<MeshRenderer>(entityOf(item))->get().materials;
}

render::ProxyTransform WorldRenderBridge::transform(u64 item) const {
    return proxyTransform(world_.get<WorldFromLocal>(entityOf(item))->get().transform);
}

bool WorldRenderBridge::selected(u64 item) const {
    for (Entity at = entityOf(item); at.valid();) {
        if (world_.has<Selected>(at)) {
            return true;
        }
        const auto owner = world_.get<world::OwnedBy>(at);
        at = owner ? owner->get().owner : Entity{};
    }
    return false;
}

Result<Option<std::vector<Eigen::Matrix4f>>, std::string> WorldRenderBridge::joints(u64 item, u32 count) const {
    const Entity entity = entityOf(item);
    const auto skin = world_.get<Skin>(entity);
    if (!skin) {
        return Ok(Option<std::vector<Eigen::Matrix4f>>());
    }
    const Skin &joints = skin->get();
    if (joints.joints.size() < count) {
        return Err("skin has " + std::to_string(joints.joints.size()) + " joints but the mesh weights " +
                   std::to_string(count));
    }
    // glTF joint matrix: inverse(mesh world) * joint world * inverse bind. The proxy transform applies the mesh's
    // world transform, so without the first factor the shared ancestors would apply twice.
    const SpaceTransform mesh_from_world = utils::inverse(world_.get<WorldFromLocal>(entity)->get().transform);
    std::vector<Eigen::Matrix4f> matrices;
    for (usize joint = 0; joint < joints.joints.size(); ++joint) {
        const auto world_from_joint = world_.get<WorldFromLocal>(joints.joints[joint]);
        if (!world_from_joint) {
            return Err("skin joint " + std::to_string(joint) + ", " + world::describe(joints.joints[joint]) +
                       ", is not placed");
        }
        Eigen::Matrix4d matrix = utils::matrix(utils::compose(mesh_from_world, world_from_joint->get().transform));
        if (joint < joints.inverse_binds.size()) {
            matrix *= joints.inverse_binds[joint];
        }
        matrices.emplace_back(matrix.cast<f32>());
    }
    return Ok(Option<std::vector<Eigen::Matrix4f>>(std::move(matrices)));
}

std::string WorldRenderBridge::describe(u64 item) const { return world::describe(entityOf(item)); }

Result<utils::RigidTransform<f64, 3>, std::string>
cameraLookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus, const Eigen::Vector3d &up) {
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

Result<render::FrameView, std::string> frameView(const world::World &world, Entity camera, f64 aspect) {
    const auto lens = world.get<CameraLens>(camera);
    if (!lens) {
        return Err(world::describe(camera) + " has no camera lens");
    }
    const auto world_from_camera = world.get<WorldFromLocal>(camera);
    if (!world_from_camera) {
        return Err("camera " + world::describe(camera) + " is not placed");
    }
    const utils::VectorScaleTransform<f64, 3> placed = placement(world_from_camera->get().transform);
    render::FrameView view;
    view.position = placed.translation();
    view.view.topLeftCorner<3, 3>() = placed.rotation().matrix().transpose().cast<f32>();
    const CameraLens &optics = lens->get();
    view.projection = render::perspective(static_cast<f32>(optics.vertical_fov), static_cast<f32>(aspect),
                                          static_cast<f32>(optics.z_near), static_cast<f32>(optics.z_far));
    return Ok(view);
}

Result<render::FrameLighting, std::string> frameLighting(world::World &world) {
    render::FrameLighting lighting;
    usize suns = 0;
    world.each<Sunlight, WorldFromLocal>([&](Entity, const Sunlight &sun, const WorldFromLocal &world_from_sun) {
        ++suns;
        lighting.direction = placement(world_from_sun.transform).rotation().matrix().col(2).cast<f32>();
        lighting.radiance = sun.radiance;
    });
    if (suns > 1) {
        return Err("the world has " + std::to_string(suns) + " placed suns, and a frame draws one");
    }
    return Ok(lighting);
}

} // namespace vernon
