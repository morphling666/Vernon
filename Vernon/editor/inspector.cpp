#include "editor/inspector.h"

#include "render/scene/mesh_geometry.h"
#include "utils/format.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace vernon {
namespace {

using Rotation = utils::Rotation<f64, 3>;

constexpr f64 degrees_per_radian = 1.0 / utils::radians(1.0);

const char *jointTypeName(physics::kinematics::JointParamType type) {
    switch (type) {
    case physics::kinematics::JointParamType::Fixed:
        return "fixed";
    case physics::kinematics::JointParamType::Revolute:
        return "revolute";
    case physics::kinematics::JointParamType::Continuous:
        return "continuous";
    case physics::kinematics::JointParamType::Prismatic:
        return "prismatic";
    case physics::kinematics::JointParamType::Planar:
        return "planar";
    case physics::kinematics::JointParamType::Spherical:
        return "spherical";
    case physics::kinematics::JointParamType::Floating:
        return "floating";
    }
    return "unknown";
}

std::string vectorText(const Eigen::Vector3d &value) {
    return utils::format("({:.3f}, {:.3f}, {:.3f})", value.x(), value.y(), value.z());
}

/// A node per material slot of `renderer`, naming the slot and its material.
void showRenderer(world::Access<InspectorReads> world, ui::Ui &ui, const MeshRenderer &renderer) {
    const ui::Ui::Scope node = ui.tree("renderer", "renderer", ui::TreeOptions{true, true});
    const auto mesh = world.get<MeshResource>(renderer.mesh);
    ui.text("mesh: " + world::describe(renderer.mesh) + (mesh ? "" : " (no mesh record)"));
    const geometry::SurfaceMesh *surface = mesh ? render::geometryMesh(mesh->get().geometry).get() : nullptr;
    const std::vector<std::string> *names =
        surface != nullptr ? &geometry::materialSlotNames(surface->attributes()) : nullptr;
    // Material instances are immutable, so they show as text rather than as editable fields.
    for (const auto &[slot, material] : renderer.materials) {
        const std::string slot_name = names != nullptr && slot < names->size() && !(*names)[slot].empty()
                                          ? (*names)[slot]
                                          : utils::format("slot {}", slot);
        const ui::Ui::Scope slot_node = ui.tree(utils::format("slot {}", slot), slot_name, ui::TreeOptions{true, true});
        if (const auto record = world.get<MaterialResource>(material)) {
            const MaterialRef &instance = record->get().instance;
            ui.text(utils::format("material: {}", instance->material().id().string()));
            ui.text(instance->parameters().dump(2));
        }
    }
}

/// Fields for the translation, rotation and scale of `entity`'s transform, now `fields`.
void showTransform(ui::Ui &ui, world::Entity entity, const TransformFields &fields) {
    const ui::Ui::Scope node = ui.tree("transform", "transform", ui::TreeOptions{true, true});
    for (Eigen::Vector3d TransformFields::*field :
         {&TransformFields::translation, &TransformFields::rotation, &TransformFields::scale}) {
        const char *label = field == &TransformFields::translation ? "translation"
                            : field == &TransformFields::rotation  ? "rotation"
                                                                   : "scale";
        ui.inputFloat3(label, label, (fields.*field).cast<f32>(),
                       [entity, fields, field](const Eigen::Vector3f &value) {
                           TransformEdited edited{entity, fields};
                           edited.fields.*field = value.cast<f64>();
                           return ui::Message(edited);
                       });
    }
}

} // namespace

Option<TransformFields> transformFields(world::Access<world::Reads<const ParentFromLocal>> world,
                                        world::Entity entity) {
    const auto placed = world.get<ParentFromLocal>(entity);
    if (!placed) {
        return none;
    }
    const SpaceTransform &transform = placed->get().transform;
    TransformFields fields;
    Eigen::Matrix3d rotation;
    if (const auto *rigid = std::get_if<utils::RigidTransform<f64, 3>>(&transform)) {
        rotation = rigid->rotation().matrix();
        fields.translation = rigid->translation();
    } else if (const auto *similarity = std::get_if<utils::SimilarityTransform<f64, 3>>(&transform)) {
        rotation = similarity->rotation().matrix();
        fields.translation = similarity->translation();
        fields.scale.setConstant(similarity->scale());
    } else {
        auto trs = utils::nearestVectorScale(transform);
        if (!trs) {
            return none;
        }
        rotation = trs.unwrap().rotation().matrix();
        fields.translation = trs.unwrap().translation();
        fields.scale = trs.unwrap().scale();
    }
    // Yaw and roll in (-180, 180] and pitch in [-90, 90], so that typed angles in those ranges read back as typed.
    fields.rotation =
        Eigen::Vector3d(std::atan2(rotation(2, 1), rotation(2, 2)), std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0)),
                        std::atan2(rotation(1, 0), rotation(0, 0))) *
        degrees_per_radian;
    return fields;
}

Result<Unit, std::string> setTransformFields(world::World &world, world::Entity entity, const TransformFields &fields) {
    const auto placed = world.get<ParentFromLocal>(entity);
    if (!placed) {
        return Err(world::describe(entity) + " has no transform to edit");
    }
    auto angles = Rotation::fromRollPitchYaw(fields.rotation / degrees_per_radian);
    if (!angles) {
        return Err(world::describe(entity) + " cannot take a non-finite rotation");
    }
    const Rotation &rotation = angles.unwrap();
    Result<SpaceTransform, utils::TransformError> transform = Err(utils::TransformError::InvalidRotation);
    if (fields.scale == Eigen::Vector3d::Ones()) {
        transform = utils::RigidTransform<f64, 3>::from(rotation, fields.translation).map([](auto value) {
            return SpaceTransform(value);
        });
    } else if (fields.scale.x() > 0.0 && (fields.scale.array() == fields.scale.x()).all()) {
        transform = utils::SimilarityTransform<f64, 3>::from(rotation, fields.scale.x(), fields.translation)
                        .map([](auto value) { return SpaceTransform(value); });
    } else {
        transform =
            utils::VectorScaleTransform<f64, 3>::from(rotation, fields.scale, fields.translation).map([](auto value) {
                return SpaceTransform(value);
            });
    }
    if (!transform) {
        return Err(world::describe(entity) + " cannot take a zero scale or a non-finite field");
    }
    const world::Entity parent = placed->get().parent;
    return world.set(entity, ParentFromLocal{parent, std::move(transform).unwrap()});
}

void inspect(world::Access<InspectorReads> world, ui::Ui &ui, world::Entity entity) {
    if (!world.alive(entity)) {
        return;
    }
    const auto name = world.get<world::Name>(entity);
    ui.text("name: " + (name ? name->get().value : world::describe(entity)));
    if (const Option<TransformFields> fields = transformFields(world, entity)) {
        showTransform(ui, entity, *fields);
    }
    if (const auto renderer = world.get<MeshRenderer>(entity)) {
        showRenderer(world, ui, renderer->get());
    }
    if (const auto lens = world.get<CameraLens>(entity)) {
        ui.text(utils::format("camera: {:.1f} degrees high, {} to {} m", lens->get().vertical_fov * degrees_per_radian,
                              lens->get().z_near, lens->get().z_far));
    }
    if (const auto sun = world.get<Sunlight>(entity)) {
        ui.text("sun: radiance " + vectorText(sun->get().radiance.cast<f64>()));
    }
    if (const auto joint = world.get<physics::Joint>(entity)) {
        ui.text(utils::format("joint: {}, {} degrees of freedom", jointTypeName(joint->get().param.type()),
                              joint->get().param.dof()));
    }
    if (const auto inertia = world.get<physics::BodyInertia>(entity)) {
        ui.text(utils::format("body: {:.3f} kg, center of mass {}", inertia->get().mass,
                              vectorText(inertia->get().center)));
    }
    if (const auto articulation = world.get<physics::Articulation>(entity)) {
        ui.text(utils::format("articulation: {} links, {} coordinates", articulation->get().links.size(),
                              articulation->get().q.size()));
    }
}

} // namespace vernon
