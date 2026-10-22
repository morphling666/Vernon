#include "scene/world_render_bridge.h"

#include "utils/transform.hpp"
#include "world/owned_by.h"

#include <type_traits>

namespace vernon {
namespace {

using world::Entity;

render::ProxyTransform proxyTransform(const SpaceTransform &transform) {
    render::ProxyTransform proxy;
    std::visit(
        [&proxy](const auto &value) {
            using Kind = std::decay_t<decltype(value)>;
            proxy.translation = value.translation();
            if constexpr (std::is_same_v<Kind, utils::AffineTransform<f64, 3>>) {
                // Lossy for a shear, which a proxy's rotation and scale cannot hold.
                auto [translation, rotation, scale] = utils::decomposeTransform<f64, 3>(value.matrix());
                // A mirror has a negative determinant, which no rotation has.
                if (rotation.determinant() < 0.0) {
                    rotation.col(0) *= -1.0;
                    scale.x() *= -1.0;
                }
                proxy.rotation = Eigen::Quaternionf(rotation.cast<f32>()).normalized();
                proxy.scale = scale.cast<f32>();
            } else {
                proxy.rotation = Eigen::Quaternionf(value.rotation().matrix().template cast<f32>()).normalized();
                if constexpr (std::is_same_v<Kind, utils::SimilarityTransform<f64, 3>>) {
                    proxy.scale = Eigen::Vector3f::Constant(static_cast<f32>(value.scale()));
                } else if constexpr (std::is_same_v<Kind, utils::VectorScaleTransform<f64, 3>>) {
                    proxy.scale = value.scale().template cast<f32>();
                }
            }
        },
        transform);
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

} // namespace vernon
