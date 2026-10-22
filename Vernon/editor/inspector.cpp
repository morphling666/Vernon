#include "editor/inspector.h"

#include "arch/ui_system/text.h"
#include "arch/ui_system/tree_view.h"
#include "logger/logger.h"
#include "physics_engine/articulation.h"
#include "physics_engine/body_inertia.h"
#include "render/scene/mesh_geometry.h"
#include "scene/render_records.h"
#include "scene/transform_hierarchy.h"
#include "utils/format.hpp"
#include "world/name.h"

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

Text *addText(GUI &gui, UIElement *parent, const std::string &label, std::string content) {
    auto *text = gui.buildElement<Text>(label);
    text->setContent(std::move(content));
    parent->addChild(text);
    return text;
}

/// A node per material slot of `renderer`, naming the slot and its material.
void addRenderer(world::World &world, GUI &gui, UIElement *parent, const MeshRenderer &renderer) {
    auto *node = gui.buildElement<TreeNode>("renderer", TreeNode::DefaultOpen | TreeNode::Framed);
    parent->addChild(node);
    const auto mesh = Mesh::cast(world, renderer.mesh);
    addText(gui, node, "mesh", "mesh: " + world::describe(renderer.mesh) + (mesh ? "" : " (no mesh record)"));
    const geometry::SurfaceMesh *surface = mesh ? render::geometryMesh(mesh.unwrap().geometry()).get() : nullptr;
    const std::vector<std::string> *names =
        surface != nullptr ? &geometry::materialSlotNames(surface->attributes()) : nullptr;
    // Material instances are immutable, so they show as text rather than as editable fields.
    for (const auto &[slot, material] : renderer.materials) {
        const std::string slot_name = names != nullptr && slot < names->size() && !(*names)[slot].empty()
                                          ? (*names)[slot]
                                          : utils::format("slot {}", slot);
        auto *slot_node = gui.buildElement<TreeNode>(slot_name, TreeNode::DefaultOpen | TreeNode::Framed);
        node->addChild(slot_node);
        if (const auto record = Material::cast(world, material)) {
            const MaterialRef &instance = record.unwrap().instance();
            addText(gui, slot_node, "material", utils::format("material: {}", instance->material().id().string()));
            addText(gui, slot_node, "parameters", instance->parameters().dump(2));
        }
    }
}

} // namespace

Option<TransformFields> transformFields(const world::World &world, world::Entity entity) {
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

void EntityInspector::show(world::World &world, world::Entity entity, GUI &gui, UIElement *parent) {
    parent->closeChildren();
    world_ = &world;
    entity_ = entity;
    translation_ = rotation_ = scale_ = nullptr;
    const auto name = world.get<world::Name>(entity);
    addText(gui, parent, "name", "name: " + (name ? name->get().value : world::describe(entity)));
    if (transformFields(world, entity)) {
        auto *transform = gui.buildElement<TreeNode>("transform", TreeNode::DefaultOpen | TreeNode::Framed);
        parent->addChild(transform);
        for (InputFloat3 **field : {&translation_, &rotation_, &scale_}) {
            const char *label = field == &translation_ ? "translation" : field == &rotation_ ? "rotation" : "scale";
            *field = gui.buildElement<InputFloat3>(label);
            (*field)->edit_handler = [this](const Eigen::Vector3f &) { writeTransform(); };
            transform->addChild(*field);
        }
        refresh();
    }
    if (const auto renderer = world.get<MeshRenderer>(entity)) {
        addRenderer(world, gui, parent, renderer->get());
    }
    if (const auto lens = world.get<CameraLens>(entity)) {
        addText(gui, parent, "camera",
                utils::format("camera: {:.1f} degrees high, {} to {} m", lens->get().vertical_fov * degrees_per_radian,
                              lens->get().z_near, lens->get().z_far));
    }
    if (const auto sun = world.get<Sunlight>(entity)) {
        addText(gui, parent, "sun", "sun: radiance " + vectorText(sun->get().radiance.cast<f64>()));
    }
    if (const auto joint = world.get<physics::Joint>(entity)) {
        addText(gui, parent, "joint",
                utils::format("joint: {}, {} degrees of freedom", jointTypeName(joint->get().param.type()),
                              joint->get().param.dof()));
    }
    if (const auto inertia = world.get<physics::BodyInertia>(entity)) {
        addText(gui, parent, "body",
                utils::format("body: {:.3f} kg, center of mass {}", inertia->get().mass,
                              vectorText(inertia->get().center)));
    }
    if (const auto articulation = world.get<physics::Articulation>(entity)) {
        addText(gui, parent, "articulation",
                utils::format("articulation: {} links, {} coordinates", articulation->get().links.size(),
                              articulation->get().q.size()));
    }
}

void EntityInspector::refresh() {
    if (translation_ == nullptr || !world_->alive(entity_)) {
        return;
    }
    if (const Option<TransformFields> fields = transformFields(*world_, entity_)) {
        translation_->setValue(fields->translation.cast<f32>());
        rotation_->setValue(fields->rotation.cast<f32>());
        scale_->setValue(fields->scale.cast<f32>());
    }
}

void EntityInspector::writeTransform() {
    TransformFields fields;
    fields.translation = translation_->value().cast<f64>();
    fields.rotation = rotation_->value().cast<f64>();
    fields.scale = scale_->value().cast<f64>();
    if (auto written = setTransformFields(*world_, entity_, fields); !written) {
        VLogging.getLogger("Editor").VWarning("{}", written.unwrap_err());
    }
}

} // namespace vernon
