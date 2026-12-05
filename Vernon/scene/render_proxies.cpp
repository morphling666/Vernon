#include "scene/render_proxies.h"

#include "render/scene/mesh_geometry.h"

#include <algorithm>

namespace vernon {
namespace {

using world::Entity;

// Kind data compares by address: a derivation keeps the previous kind data when it is equal.
bool sameProxy(const DrawnProxy &left, const DrawnProxy &right) {
    return left.mesh == right.mesh && left.section_materials == right.section_materials &&
           left.transform == right.transform && left.instances == right.instances &&
           left.kind_data == right.kind_data && left.local_bounds == right.local_bounds &&
           left.selected == right.selected;
}

bool selected(world::Access<world::Reads<const Selected, const world::OwnedBy>> world, Entity entity) {
    for (Entity at = entity; at.valid();) {
        if (world.has<Selected>(at)) {
            return true;
        }
        const auto owner = world.get<world::OwnedBy>(at);
        at = owner ? owner->get().owner : Entity{};
    }
    return false;
}

/// The joint matrices posing `entity`'s skinned `geometry` in its local space, identities without a `Skin`.
Result<std::vector<f32>, std::string> poseBones(world::Access<world::Reads<const Skin, const WorldFromLocal>> world,
                                                Entity entity, const SpaceTransform &world_from_local,
                                                const render::Geometry &geometry) {
    const u32 count =
        geometry.payloadAs<render::MeshPayload>().expect("a skinned mesh derives a MeshPayload").get().jointCount();
    std::vector<f32> bones(static_cast<usize>(count) * 16);
    const auto skin = world.get<Skin>(entity);
    if (!skin) {
        for (u32 joint = 0; joint < count; ++joint) {
            const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor> identity = Eigen::Matrix4f::Identity();
            std::copy_n(identity.data(), 16, bones.begin() + static_cast<std::ptrdiff_t>(joint * 16));
        }
        return Ok(std::move(bones));
    }
    const Skin &joints = skin->get();
    if (joints.joints.size() < count) {
        return Err("skin has " + std::to_string(joints.joints.size()) + " joints but the mesh weights " +
                   std::to_string(count));
    }
    // glTF joint matrix: inverse(mesh world) * joint world * inverse bind. The proxy transform applies the mesh's
    // world transform, so without the first factor the shared ancestors would apply twice.
    const SpaceTransform mesh_from_world = utils::inverse(world_from_local);
    bones.resize(joints.joints.size() * 16);
    for (usize joint = 0; joint < joints.joints.size(); ++joint) {
        const auto world_from_joint = world.get<WorldFromLocal>(joints.joints[joint]);
        if (!world_from_joint) {
            return Err("skin joint " + std::to_string(joint) + ", " + world::describe(joints.joints[joint]) +
                       ", is not placed");
        }
        Eigen::Matrix4d matrix = utils::matrix(utils::compose(mesh_from_world, world_from_joint->get().transform));
        if (joint < joints.inverse_binds.size()) {
            matrix *= joints.inverse_binds[joint];
        }
        const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor> bone = matrix.cast<f32>();
        std::copy_n(bone.data(), 16, bones.begin() + static_cast<std::ptrdiff_t>(joint * 16));
    }
    return Ok(std::move(bones));
}

} // namespace

render::ProxyTransform proxyTransform(const SpaceTransform &transform) {
    const utils::VectorScaleTransform<f64, 3> placed =
        utils::nearestVectorScale(transform).expect("a space transform is invertible");
    render::ProxyTransform proxy;
    proxy.translation = placed.translation();
    proxy.rotation = Eigen::Quaternionf(placed.rotation().matrix().cast<f32>()).normalized();
    proxy.scale = placed.scale().cast<f32>();
    return proxy;
}

Result<Option<DrawnProxy>, std::string> deriveProxy(ProxyInputs world, Entity entity, const DrawnProxy *previous) {
    const auto renderer = world.get<MeshRenderer>(entity);
    const auto world_from_local = world.get<WorldFromLocal>(entity);
    const auto resource = renderer ? world.get<MeshResource>(renderer->get().mesh) : none;
    if (!renderer || !world_from_local || !resource) {
        return Ok(Option<DrawnProxy>());
    }
    const auto placed = world.get<MeshInstances>(entity);
    if (placed && placed->get().transforms.empty()) {
        return Ok(Option<DrawnProxy>());
    }
    const render::Geometry &geometry = resource->get().geometry;
    DrawnProxy proxy;
    proxy.mesh = renderer->get().mesh;
    if (placed) {
        for (const SpaceTransform &instance : placed->get().transforms) {
            proxy.instances.push_back(proxyTransform(instance));
        }
    }
    for (const render::GeometrySection &section : geometry.sections) {
        const auto assigned = renderer->get().materials.find(section.slot);
        const bool recorded =
            assigned != renderer->get().materials.end() && world.has<MaterialResource>(assigned->second);
        proxy.section_materials.push_back(recorded ? assigned->second : Entity{});
    }
    proxy.transform = proxyTransform(world_from_local->get().transform);
    if (geometry.kind == render::skinnedMeshKind()) {
        auto bones = poseBones(world, entity, world_from_local->get().transform, geometry);
        if (!bones) {
            return Err(world::describe(entity) + ": " + bones.unwrap_err());
        }
        const auto *held =
            previous != nullptr ? dynamic_cast<const render::SkinPose *>(previous->kind_data.get()) : nullptr;
        if (held != nullptr && held->bones == bones.unwrap()) {
            proxy.kind_data = previous->kind_data;
        } else {
            proxy.kind_data = std::make_shared<const render::SkinPose>(std::move(bones).unwrap());
        }
    } else if (geometry.kind == render::deformedMeshKind() || geometry.kind == render::particleMeshKind()) {
        const auto deformation = world.get<Deformation>(entity);
        if (!deformation || deformation->get().pose == nullptr) {
            return Err(world::describe(entity) + ": a deformed or particle mesh draws once a Deformation poses it");
        }
        proxy.kind_data = deformation->get().pose;
    }
    auto bounds = geometry.kind->kindDataBounds(geometry, proxy.kind_data.get());
    if (!bounds) {
        return Err(world::describe(entity) + ": " + bounds.unwrap_err());
    }
    proxy.local_bounds = bounds.unwrap();
    proxy.selected = selected(world, entity);
    return Ok(Option<DrawnProxy>(std::move(proxy)));
}

RenderProxies::RenderProxies(world::World &world)
    : renderers_(world.cursor<MeshRenderer>()), instances_(world.cursor<MeshInstances>()),
      transforms_(world.cursor<WorldFromLocal>()), meshes_(world.cursor<MeshResource>()),
      materials_(world.cursor<MaterialResource>()), skins_(world.cursor<Skin>()),
      deformations_(world.cursor<Deformation>()), selected_(world.cursor<Selected>()),
      owners_(world.cursor<world::OwnedBy>()) {}

void RenderProxies::update(Context &context) {
    // In the order the changes list them, so proxies are derived, and later mirrored, deterministically.
    std::vector<Entity> dirty;
    std::unordered_set<Entity> seen;
    const auto mark = [&](Entity entity) {
        if (seen.insert(entity).second) {
            dirty.push_back(entity);
        }
    };
    const auto changed = [](const world::Changes &changes, const auto &visit) {
        for (const auto *list : {&changes.removed, &changes.added, &changes.changed}) {
            for (const Entity entity : *list) {
                visit(entity);
            }
        }
    };
    const auto users = [&](const std::unordered_map<Entity, std::unordered_set<Entity>> &index, Entity used) {
        const auto found = index.find(used);
        if (found != index.end()) {
            std::vector<Entity> sorted(found->second.begin(), found->second.end());
            std::sort(sorted.begin(), sorted.end(), [](Entity left, Entity right) { return left.index < right.index; });
            std::for_each(sorted.begin(), sorted.end(), mark);
        }
    };

    // Reindexed before the record and joint changes are mapped to their users, which must include new renderers.
    const auto reindexed = [&](Entity entity) {
        reindex(context, entity);
        mark(entity);
    };
    changed(context.changes(renderers_), reindexed);
    changed(context.changes(instances_), [&](Entity entity) {
        if (uses_.count(entity) != 0) {
            mark(entity);
        }
    });
    changed(context.changes(skins_), reindexed);
    changed(context.changes(deformations_), [&](Entity entity) {
        if (uses_.count(entity) != 0) {
            mark(entity);
        }
    });
    changed(context.changes(transforms_), [&](Entity entity) {
        if (uses_.count(entity) != 0) {
            mark(entity);
        }
        users(joint_users_, entity);
    });
    changed(context.changes(meshes_), [&](Entity entity) { users(mesh_users_, entity); });
    changed(context.changes(materials_), [&](Entity entity) { users(material_users_, entity); });
    std::unordered_set<Entity> owned;
    const auto selection = [&](Entity entity) {
        if (context.alive(entity)) {
            addOwned(context, entity, owned);
        }
    };
    changed(context.changes(selected_), selection);
    changed(context.changes(owners_), selection);
    std::vector<Entity> sorted_owned(owned.begin(), owned.end());
    std::sort(sorted_owned.begin(), sorted_owned.end(),
              [](Entity left, Entity right) { return left.index < right.index; });
    std::for_each(sorted_owned.begin(), sorted_owned.end(), mark);

    for (const Entity entity : dirty) {
        if (!context.alive(entity)) {
            continue;
        }
        const auto previous = context.get<DrawnProxy>(entity);
        auto derived = deriveProxy(context, entity, previous ? &previous->get() : nullptr);
        if (!derived) {
            context.remove<DrawnProxy>(entity).expect("a dirty renderer is alive");
            context.set(entity, UndrawnProxy{std::move(derived).unwrap_err()}).expect("a dirty renderer is alive");
            continue;
        }
        context.remove<UndrawnProxy>(entity).expect("a dirty renderer is alive");
        if (derived.unwrap()) {
            context.set(entity, std::move(*derived.unwrap())).expect("a dirty renderer is alive");
        } else {
            context.remove<DrawnProxy>(entity).expect("a dirty renderer is alive");
        }
    }
}

void RenderProxies::reindex(const Context &world, Entity renderer) {
    unindex(renderer);
    const auto drawn = world.get<MeshRenderer>(renderer);
    if (!drawn) {
        return;
    }
    Uses &uses = uses_[renderer];
    uses.mesh = drawn->get().mesh;
    mesh_users_[uses.mesh].insert(renderer);
    for (const auto &[slot, material] : drawn->get().materials) {
        uses.materials.push_back(material);
        material_users_[material].insert(renderer);
    }
    if (const auto skin = world.get<Skin>(renderer)) {
        uses.joints = skin->get().joints;
        for (const Entity joint : uses.joints) {
            joint_users_[joint].insert(renderer);
        }
    }
}

void RenderProxies::unindex(Entity renderer) {
    const auto found = uses_.find(renderer);
    if (found == uses_.end()) {
        return;
    }
    const auto drop = [&](std::unordered_map<Entity, std::unordered_set<Entity>> &index, Entity used) {
        const auto users = index.find(used);
        if (users != index.end() && users->second.erase(renderer) != 0 && users->second.empty()) {
            index.erase(users);
        }
    };
    drop(mesh_users_, found->second.mesh);
    for (const Entity material : found->second.materials) {
        drop(material_users_, material);
    }
    for (const Entity joint : found->second.joints) {
        drop(joint_users_, joint);
    }
    uses_.erase(found);
}

void RenderProxies::addOwned(const Context &world, Entity entity, std::unordered_set<Entity> &dirty) const {
    if (uses_.count(entity) != 0) {
        dirty.insert(entity);
    }
    for (const Entity part : world.sources<world::OwnedBy>(entity)) {
        addOwned(world, part, dirty);
    }
}

Result<Unit, std::string> validateProxies(world::World &world) {
    Result<Unit, std::string> valid = Ok(unit);
    world.each<MeshRenderer>([&](Entity entity, const MeshRenderer &) {
        if (!valid) {
            return;
        }
        const auto drawn = world.get<DrawnProxy>(entity);
        const auto undrawn = world.get<UndrawnProxy>(entity);
        auto derived = deriveProxy(world, entity, drawn ? &drawn->get() : nullptr);
        const std::string name = world::describe(entity);
        if (drawn && undrawn) {
            valid = Err(name + " is both drawn and undrawn");
        } else if (!derived) {
            if (!undrawn || undrawn->get().reason != derived.unwrap_err()) {
                valid = Err(name + " cannot draw but does not say why");
            }
        } else if (derived.unwrap().has_value() != drawn.has_value() || undrawn ||
                   (drawn && !sameProxy(drawn->get(), *derived.unwrap()))) {
            valid = Err(name + " draws a stale proxy");
        }
    });
    if (!valid) {
        return valid;
    }
    world.each<DrawnProxy>([&](Entity entity, const DrawnProxy &) {
        if (valid && !world.has<MeshRenderer>(entity)) {
            valid = Err(world::describe(entity) + " draws a proxy without a renderer");
        }
    });
    world.each<UndrawnProxy>([&](Entity entity, const UndrawnProxy &) {
        if (valid && !world.has<MeshRenderer>(entity)) {
            valid = Err(world::describe(entity) + " has an undrawn proxy without a renderer");
        }
    });
    return valid;
}

} // namespace vernon
