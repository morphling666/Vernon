#include "scene/scene_render_bridge.h"

#include "render/light/light.h"
#include "utils/transform.hpp"

namespace vernon {
namespace {

render::ProxyTransform proxyTransform(const Eigen::Matrix4f &model) {
    auto [translation, rotation, scale] = utils::decomposeTransform<f32, 3>(model);
    // A mirroring model has a negative determinant, which no rotation has.
    if (rotation.determinant() < 0.0F) {
        rotation.col(0) *= -1.0F;
        scale.x() *= -1.0F;
    }
    render::ProxyTransform transform;
    transform.translation = translation.cast<f64>();
    transform.rotation = Eigen::Quaternionf(rotation).normalized();
    transform.scale = scale;
    return transform;
}

} // namespace

SceneRenderBridge::SceneRenderBridge(Scene &scene, RenderTables &tables) : tables_(tables) {
    utils::EventBundle::connect<Scene::AddObject>(&scene, this,
                                                  [this](const Scene::AddObject &event) { addObject(event.obj); });
    utils::EventBundle::connect<Scene::RemoveObject>(
        &scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    for (const std::shared_ptr<Object> &object : scene.getObjects()) {
        addObject(object.get());
    }
}

SceneRenderBridge::~SceneRenderBridge() {
    for (const auto &[component, owner] : owners_) {
        tables_.remove(item(component));
    }
}

Option<render::RenderProxyHandle> SceneRenderBridge::proxy(const GeometryComponent *component) const {
    return tables_.proxy(item(component));
}

void SceneRenderBridge::setSelection(const std::vector<Object *> &objects) {
    selection_.clear();
    selection_.insert(objects.begin(), objects.end());
}

Option<Object *> SceneRenderBridge::objectAt(u32 object_id) const {
    const Option<RenderTables::Item> drawn = tables_.itemAt(object_id);
    if (!drawn || drawn->source != this) {
        return std::nullopt;
    }
    return owners_.at(&component(drawn->id));
}

MeshHandle SceneRenderBridge::mesh(u64 item) const { return component(item).mesh(); }

const SlotMaterials &SceneRenderBridge::materials(u64 item) const { return component(item).materials(); }

render::ProxyTransform SceneRenderBridge::transform(u64 item) const {
    return proxyTransform(component(item).worldTransform());
}

bool SceneRenderBridge::selected(u64 item) const {
    for (const utils::Transform3f *node = &component(item); node != nullptr; node = node->parent()) {
        if (selection_.count(node) != 0) {
            return true;
        }
    }
    return false;
}

Result<Option<std::vector<Eigen::Matrix4f>>, std::string> SceneRenderBridge::joints(u64 /*item*/, u32 /*count*/) const {
    return Ok(Option<std::vector<Eigen::Matrix4f>>());
}

std::string SceneRenderBridge::describe(u64 item) const { return "component '" + component(item).name() + "'"; }

void SceneRenderBridge::addObject(Object *object) {
    object->geometries().visit([this, object](GeometryComponent *component) { addComponent(component, object); });
    for (Object *child : object->objects()) {
        addObject(child);
    }
}

void SceneRenderBridge::removeObject(Object *object) {
    object->geometries().visit([this](GeometryComponent *component) { removeComponent(component); });
    for (Object *child : object->objects()) {
        removeObject(child);
    }
}

void SceneRenderBridge::addComponent(GeometryComponent *component, Object *owner) {
    if (!owners_.emplace(component, owner).second) {
        return;
    }
    tables_.add(item(component));
    utils::EventBundle::connect<MaterialUpdate>(
        component, this, [this, component](const MaterialUpdate &) { tables_.markMaterials(item(component)); });
    utils::EventBundle::connect<Primitive3f::TransformUpdate>(
        component, this,
        [this, component](const Primitive3f::TransformUpdate &) { tables_.markMoved(item(component)); });
}

void SceneRenderBridge::removeComponent(GeometryComponent *component) {
    if (owners_.erase(component) == 0) {
        return;
    }
    utils::EventBundle::disconnect<MaterialUpdate>(component, this);
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(component, this);
    tables_.remove(item(component));
}

Result<Unit, std::string> SceneRenderBridge::validate() const {
    for (const auto &[component, owner] : owners_) {
        if (owner == nullptr || component->parent() != owner) {
            return Err(describe(reinterpret_cast<u64>(component)) + " must be a geometry component of its owner");
        }
    }
    return Ok(unit);
}

render::FrameView frameView(Camera &camera) {
    render::FrameView view;
    view.position = camera.position().cast<f64>();
    view.view = camera.view();
    view.view.block<3, 1>(0, 3).setZero();
    view.projection = camera.projection();
    return view;
}

render::FrameLighting frameLighting(Scene &scene) {
    render::FrameLighting lighting;
    for (const std::shared_ptr<Light> &light : scene.getLights()) {
        auto *sun = dynamic_cast<DirectionalLight *>(light.get());
        if (sun != nullptr) {
            lighting.direction = -sun->direction().normalized();
            lighting.radiance = sun->radiance();
            break;
        }
    }
    return lighting;
}

} // namespace vernon
