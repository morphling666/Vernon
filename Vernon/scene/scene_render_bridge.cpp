#include "scene/scene_render_bridge.h"

#include "asset/asset_service.h"
#include "render/frame/frame_feature.h"
#include "render/light/light.h"
#include "utils/transform.hpp"

#include <algorithm>

namespace vernon {
namespace {

using render::material::MaterialInstance;

render::GeometryDesc geometryDesc(const render::Geometry &geometry) {
    return render::GeometryDesc{geometry.kind, geometry.mesh, geometry.usage, geometry.terrain};
}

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

std::string contentKey(const MaterialInstance &instance) {
    return instance.material().id().string() + "\n" + instance.parameters().dump();
}

} // namespace

SceneRenderBridge::SceneRenderBridge(Scene &scene) {
    utils::EventBundle::connect<Scene::AddObject>(&scene, this,
                                                  [this](const Scene::AddObject &event) { addObject(event.obj); });
    utils::EventBundle::connect<Scene::RemoveObject>(
        &scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    for (const std::shared_ptr<Object> &object : scene.getObjects()) {
        addObject(object.get());
    }
}

Option<render::RenderProxyHandle> SceneRenderBridge::proxy(const GeometryComponent *component) const {
    const auto found = components_.find(component);
    return found != components_.end() ? found->second.holdings.proxy : std::nullopt;
}

void SceneRenderBridge::setSelection(const std::vector<Object *> &objects) {
    selection_.clear();
    selection_.insert(objects.begin(), objects.end());
}

Option<Object *> SceneRenderBridge::objectAt(u32 object_id) const {
    const u32 id = object_id & ~render::selected_object_bit;
    if (id == 0) {
        return std::nullopt;
    }
    for (const auto &[component, entry] : components_) {
        if (entry.holdings.proxy && entry.holdings.proxy->index + 1 == id) {
            return entry.owner;
        }
    }
    return std::nullopt;
}

render::ProxyFlags SceneRenderBridge::proxyFlags(const GeometryComponent &component) const {
    const render::ProxyFlags flags = render::RenderProxyDesc{}.flags | render::ProxyFlags::Selectable;
    for (const utils::Transform3f *node = &component; node != nullptr; node = node->parent()) {
        if (selection_.count(node) != 0) {
            return flags | render::ProxyFlags::Selected;
        }
    }
    return flags;
}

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
    const auto [found, inserted] = components_.try_emplace(component);
    if (!inserted) {
        return;
    }
    ComponentEntry *entry = &found->second;
    entry->component = component;
    entry->owner = owner;
    utils::EventBundle::connect<MaterialUpdate>(component, this,
                                                [entry](const MaterialUpdate &) { entry->materials_dirty = true; });
    utils::EventBundle::connect<Primitive3f::TransformUpdate>(
        component, this, [entry](const Primitive3f::TransformUpdate &) { entry->transform_dirty = true; });
}

void SceneRenderBridge::removeComponent(GeometryComponent *component) {
    const auto found = components_.find(component);
    if (found == components_.end()) {
        return;
    }
    utils::EventBundle::disconnect<MaterialUpdate>(component, this);
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(component, this);
    retired_.push_back(std::move(found->second.holdings));
    components_.erase(found);
}

Result<Unit, std::string> SceneRenderBridge::synchronize() {
    while (!retired_.empty()) {
        const Holdings holdings = std::move(retired_.back());
        retired_.pop_back();
        auto released = release(holdings);
        if (!released) {
            return released;
        }
    }
    for (auto &[component, entry] : components_) {
        const MeshHandle &mesh = component->mesh();
        if (mesh == entry.holdings.mesh) {
            continue;
        }
        if (mesh.valid()) {
            auto acquired = acquireMesh(mesh);
            if (!acquired) {
                return acquired;
            }
        }
        auto released = releaseMesh(entry.holdings.mesh);
        if (!released) {
            return released;
        }
        entry.holdings.mesh = mesh;
        entry.mesh_revision = 0;
    }
    auto mirrored = mirrorMeshes();
    if (!mirrored) {
        return mirrored;
    }

    for (auto &[component, entry] : components_) {
        const MeshEntry *mesh = entry.holdings.mesh.valid() ? &meshes_.at(entry.holdings.mesh) : nullptr;
        if (mesh == nullptr) {
            entry.sections.clear();
            entry.materials_dirty = true;
        } else if (entry.materials_dirty || entry.sections_revision != mesh->source_revision) {
            auto sections = resolveSections(entry, entry.holdings.mesh.row().unwrap().get().value);
            if (!sections) {
                return Err(std::move(sections).unwrap_err());
            }
            entry.sections = std::move(sections).unwrap();
            entry.sections_revision = mesh->source_revision;
            entry.materials_dirty = false;
        }
        auto synchronized = synchronizeComponent(entry, mesh, entry.sections);
        if (!synchronized) {
            return synchronized;
        }
    }
    return Ok(unit);
}

Result<std::vector<SceneRenderBridge::SectionMaterial>, std::string>
SceneRenderBridge::resolveSections(const ComponentEntry &entry, const render::Geometry &geometry) {
    std::vector<SectionMaterial> sections;
    const SlotMaterials &materials = entry.component->materials();
    for (const render::GeometrySection &section : geometry.sections) {
        const u32 slot = section.slot;
        const auto assigned = materials.find(slot);
        MaterialRef instance = assigned != materials.end() ? assigned->second : nullptr;
        if (instance == nullptr) {
            if (default_material_ == nullptr) {
                auto loaded = asset::AssetService::load<MaterialInstance>(asset::AssetId("materials/default_lit"));
                if (!loaded) {
                    return Err("component '" + entry.component->name() + "' slot " + std::to_string(slot) + ": " +
                               loaded.unwrap_err());
                }
                default_material_ = loaded.unwrap().shared();
            }
            instance = default_material_;
        }
        sections.push_back({contentKey(*instance), std::move(instance)});
    }
    return Ok(std::move(sections));
}

Result<Unit, std::string> SceneRenderBridge::synchronizeComponent(ComponentEntry &entry, const MeshEntry *mesh,
                                                                  const std::vector<SectionMaterial> &sections) {
    Holdings &held = entry.holdings;
    const bool materials_changed =
        !std::equal(sections.begin(), sections.end(), held.materials.begin(), held.materials.end(),
                    [](const SectionMaterial &section, const std::string &key) { return section.key == key; });
    // Acquired before the old ones are released, so a row both use survives.
    if (materials_changed) {
        for (const SectionMaterial &section : sections) {
            auto acquired = acquireMaterial(section);
            if (!acquired) {
                return acquired;
            }
        }
    }
    if (mesh == nullptr) {
        if (held.proxy) {
            auto removed = proxies_.remove(*held.proxy);
            if (!removed) {
                return removed;
            }
            held.proxy.reset();
        }
        entry.pose.reset();
    } else {
        std::vector<render::MaterialInstanceHandle> handles;
        if (!held.proxy || entry.mesh_revision != mesh->revision || materials_changed) {
            for (const SectionMaterial &section : sections) {
                handles.push_back(material_rows_.at(section.key).handle);
            }
        }
        const render::Geometry &geometry = geometry_.find(mesh->geometry).unwrap().get().value;
        auto pose = currentPose(entry, geometry);
        if (!pose) {
            return Err("component '" + entry.component->name() + "': " + pose.unwrap_err());
        }
        Eigen::AlignedBox3f bounds = geometry.bounds;
        if (pose.unwrap() != nullptr) {
            auto posed = render::posedBounds(geometry, *pose.unwrap());
            if (!posed) {
                return Err(std::move(posed).unwrap_err());
            }
            bounds = posed.unwrap();
        }
        if (!held.proxy) {
            render::RenderProxyDesc desc;
            desc.geometry = mesh->geometry;
            desc.section_materials = handles;
            desc.pose = pose.unwrap();
            desc.local_bounds = bounds;
            desc.transform = proxyTransform(entry.component->worldTransform());
            desc.flags = proxyFlags(*entry.component);
            auto added = proxies_.add(desc);
            if (!added) {
                return Err(std::move(added).unwrap_err());
            }
            held.proxy = added.unwrap();
        } else {
            if (entry.mesh_revision != mesh->revision) {
                auto set = proxies_.setGeometry(*held.proxy, mesh->geometry, bounds, handles);
                if (!set) {
                    return set;
                }
            } else if (materials_changed) {
                for (usize section = 0; section < sections.size(); ++section) {
                    if (sections[section].key == held.materials[section]) {
                        continue;
                    }
                    auto set = proxies_.setSectionMaterial(*held.proxy, static_cast<u32>(section), handles[section]);
                    if (!set) {
                        return set;
                    }
                }
            }
            if (entry.transform_dirty) {
                auto set = proxies_.setTransform(*held.proxy, proxyTransform(entry.component->worldTransform()));
                if (!set) {
                    return set;
                }
            }
            if (pose.unwrap() != entry.pose) {
                auto set = proxies_.setPose(*held.proxy, pose.unwrap(), bounds);
                if (!set) {
                    return set;
                }
            }
            const render::ProxyFlags flags = proxyFlags(*entry.component);
            if (proxies_.find(*held.proxy).unwrap().get().flags != flags) {
                auto set = proxies_.setFlags(*held.proxy, flags);
                if (!set) {
                    return set;
                }
            }
        }
        entry.mesh_revision = mesh->revision;
        entry.pose = std::move(pose).unwrap();
    }
    entry.transform_dirty = false;
    if (!materials_changed) {
        return Ok(unit);
    }
    for (const std::string &key : held.materials) {
        auto released = releaseMaterial(key);
        if (!released) {
            return released;
        }
    }
    held.materials.clear();
    for (const SectionMaterial &section : sections) {
        held.materials.push_back(section.key);
    }
    return Ok(unit);
}

Result<std::shared_ptr<const render::SkinPose>, std::string>
SceneRenderBridge::currentPose(const ComponentEntry &entry, const render::Geometry &geometry) const {
    if (geometry.kind != render::GeometryKind::SkinnedMesh) {
        return Ok(std::shared_ptr<const render::SkinPose>());
    }
    const SkinComponent *skin = entry.component->skin();
    const u32 joints = skin != nullptr ? skin->jointCount() : geometry.jointCount();
    if (joints < geometry.jointCount()) {
        return Err("skin '" + skin->name() + "' has " + std::to_string(joints) + " joints but the mesh weights " +
                   std::to_string(geometry.jointCount()));
    }
    std::vector<f32> bones(static_cast<usize>(joints) * 16);
    // glTF joint matrix: inverse(mesh world) * joint world * inverse bind. The proxy transform applies the mesh's
    // world transform, so without the first factor the shared ancestors would apply twice.
    const Eigen::Matrix4f mesh_from_world =
        skin != nullptr ? Eigen::Matrix4f(entry.component->worldTransform().inverse()) : Eigen::Matrix4f::Identity();
    for (u32 joint = 0; joint < joints; ++joint) {
        const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor> bone =
            skin != nullptr ? Eigen::Matrix4f(mesh_from_world * skin->joints()[joint]->getWorldTransform() *
                                              skin->invBindMatrix()[joint])
                            : Eigen::Matrix4f::Identity();
        std::copy_n(bone.data(), 16, bones.begin() + static_cast<std::ptrdiff_t>(joint * 16));
    }
    if (entry.pose != nullptr && entry.pose->bones == bones) {
        return Ok(entry.pose);
    }
    return Ok(std::shared_ptr<const render::SkinPose>(std::make_shared<render::SkinPose>(render::SkinPose{bones})));
}

Result<Unit, std::string> SceneRenderBridge::release(const Holdings &holdings) {
    if (holdings.proxy) {
        auto removed = proxies_.remove(*holdings.proxy);
        if (!removed) {
            return removed;
        }
    }
    for (const std::string &key : holdings.materials) {
        auto released = releaseMaterial(key);
        if (!released) {
            return released;
        }
    }
    return releaseMesh(holdings.mesh);
}

Result<Unit, std::string> SceneRenderBridge::acquireMesh(const MeshHandle &mesh) {
    const auto found = meshes_.find(mesh);
    if (found != meshes_.end()) {
        ++found->second.users;
        return Ok(unit);
    }
    const MeshRow &row = mesh.row().expect("a valid mesh handle names a live resource").get();
    auto added = geometry_.add(geometryDesc(row.value));
    if (!added) {
        return Err(std::move(added).unwrap_err());
    }
    meshes_.emplace(mesh, MeshEntry{added.unwrap(), row.revision, row.value.writes, 1, 1});
    return Ok(unit);
}

Result<Unit, std::string> SceneRenderBridge::releaseMesh(const MeshHandle &mesh) {
    if (!mesh.valid()) {
        return Ok(unit);
    }
    const auto found = meshes_.find(mesh);
    if (found == meshes_.end()) {
        return Err("scene render bridge releases a mesh it does not hold");
    }
    if (--found->second.users > 0) {
        return Ok(unit);
    }
    auto removed = geometry_.remove(found->second.geometry);
    if (!removed) {
        return removed;
    }
    meshes_.erase(found);
    return Ok(unit);
}

Result<Unit, std::string> SceneRenderBridge::mirrorMeshes() {
    for (auto &[mesh, entry] : meshes_) {
        const MeshRow &row = mesh.row().expect("a held mesh handle keeps its resource live").get();
        const render::Geometry &source = row.value;
        if (row.revision != entry.source_revision) {
            auto set = geometry_.set(entry.geometry, geometryDesc(source));
            if (!set) {
                return set;
            }
        } else if (source.writes != entry.source_writes) {
            auto written = geometry_.write(entry.geometry, source.mesh);
            if (!written) {
                return written;
            }
        } else {
            continue;
        }
        entry.source_revision = row.revision;
        entry.source_writes = source.writes;
        ++entry.revision;
    }
    return Ok(unit);
}

Result<Unit, std::string> SceneRenderBridge::acquireMaterial(const SectionMaterial &material) {
    const auto found = material_rows_.find(material.key);
    if (found != material_rows_.end()) {
        ++found->second.users;
        return Ok(unit);
    }
    auto added = materials_.add(material.instance);
    if (!added) {
        return Err(std::move(added).unwrap_err());
    }
    material_rows_.emplace(material.key, MaterialEntry{added.unwrap(), 1});
    return Ok(unit);
}

Result<Unit, std::string> SceneRenderBridge::releaseMaterial(const std::string &key) {
    const auto found = material_rows_.find(key);
    if (found == material_rows_.end()) {
        return Err("scene render bridge releases a material it does not hold");
    }
    if (--found->second.users > 0) {
        return Ok(unit);
    }
    auto removed = materials_.remove(found->second.handle);
    if (!removed) {
        return removed;
    }
    material_rows_.erase(found);
    return Ok(unit);
}

Result<Unit, std::string> SceneRenderBridge::validate() const {
    for (auto valid : {proxies_.validate(), geometry_.validate(), materials_.validate()}) {
        if (!valid) {
            return valid;
        }
    }
    std::unordered_map<MeshHandle, usize> mesh_users;
    std::unordered_map<std::string, usize> material_users;
    usize proxies = 0;
    const auto count = [&](const Holdings &holdings) {
        if (holdings.mesh.valid()) {
            ++mesh_users[holdings.mesh];
        }
        for (const std::string &key : holdings.materials) {
            ++material_users[key];
        }
        proxies += holdings.proxy ? 1 : 0;
    };
    for (const auto &[component, entry] : components_) {
        count(entry.holdings);
        if (!entry.holdings.proxy) {
            continue;
        }
        const std::string name = "component '" + component->name() + "'";
        const auto mesh = meshes_.find(entry.holdings.mesh);
        if (mesh == meshes_.end()) {
            return Err(name + " has a proxy without geometry");
        }
        auto proxy = proxies_.find(*entry.holdings.proxy);
        if (!proxy) {
            return Err(name + " holds a removed proxy");
        }
        const usize sections = entry.holdings.mesh.row().unwrap().get().value.sections.size();
        if (proxy.unwrap().get().geometry != mesh->second.geometry || proxy.unwrap().get().sections.count != sections ||
            entry.holdings.materials.size() != sections) {
            return Err(name + " has a proxy that disagrees with its mesh");
        }
        const bool skinned =
            geometry_.find(mesh->second.geometry).unwrap().get().value.kind == render::GeometryKind::SkinnedMesh;
        if (proxy.unwrap().get().pose != entry.pose || skinned != (entry.pose != nullptr)) {
            return Err(name + " must show its own pose exactly when its geometry is skinned");
        }
        if (entry.owner == nullptr || entry.component->parent() != entry.owner) {
            return Err(name + " must be a geometry component of its owner");
        }
        for (usize section = 0; section < entry.holdings.materials.size(); ++section) {
            const auto row = material_rows_.find(entry.holdings.materials[section]);
            const Option<render::MaterialInstanceHandle> drawn =
                proxies_.sectionMaterial(*entry.holdings.proxy, static_cast<u32>(section));
            if (row == material_rows_.end() || !drawn || *drawn != row->second.handle) {
                return Err(name + " section " + std::to_string(section) + " draws a material it does not hold");
            }
        }
    }
    for (const Holdings &holdings : retired_) {
        count(holdings);
    }
    for (const auto &[mesh, entry] : meshes_) {
        if (entry.users == 0 || entry.users != mesh_users[mesh]) {
            return Err("scene render bridge holds a mesh with a wrong user count");
        }
        if (!geometry_.contains(entry.geometry)) {
            return Err("scene render bridge mesh names a removed geometry");
        }
    }
    for (const auto &[key, entry] : material_rows_) {
        if (entry.users == 0 || entry.users != material_users[key] || !materials_.contains(entry.handle)) {
            return Err("scene render bridge holds a material with a wrong user count");
        }
    }
    if (mesh_users.size() != meshes_.size() || material_users.size() != material_rows_.size() ||
        proxies != proxies_.size() || meshes_.size() != geometry_.size() ||
        material_rows_.size() != materials_.size()) {
        return Err("scene render bridge tables hold rows no component holds");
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
