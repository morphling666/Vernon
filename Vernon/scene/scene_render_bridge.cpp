#include "scene/scene_render_bridge.h"

#include "asset/asset_service.h"
#include "render/frame/frame_feature.h"
#include "render/light/light.h"
#include "utils/transform.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <tuple>

namespace vernon {
namespace {

using geometry::VertexAttrTag;
using render::material::MaterialInstance;

struct BuiltMesh {
    std::shared_ptr<render::StaticMeshData> data = std::make_shared<render::StaticMeshData>();
    std::vector<render::GeometrySection> sections;
    std::vector<std::string> groups;
    // Null unless every group carries joint influences.
    std::shared_ptr<render::SkinStreams> skin;
};

/// Appends a group's first four joint influences (glTF JOINTS_0 / WEIGHTS_0), renormalized, since importers quantize
/// weights.
Result<Unit, std::string> appendSkin(const geometry::PrimitiveAttrBuffer &buffer, usize count,
                                     render::SkinStreams &skin, const std::string &group) {
    const auto joints = buffer.attributeBuffer().find(VertexAttrTag(VertexAttrTag::JointIndex));
    const auto weights = buffer.attributeBuffer().find(VertexAttrTag(VertexAttrTag::JointWeight));
    if (joints->second.size() != count || weights->second.size() != count) {
        return Err("mesh group '" + group + "' lacks joint influences for every vertex");
    }
    const auto *joint_rows = reinterpret_cast<const i32 *>(joints->second.data());
    const auto *weight_rows = reinterpret_cast<const f32 *>(weights->second.data());
    for (usize vertex = 0; vertex < count; ++vertex) {
        const f32 sum = weight_rows[vertex * 4] + weight_rows[(vertex * 4) + 1] + weight_rows[(vertex * 4) + 2] +
                        weight_rows[(vertex * 4) + 3];
        if (!(sum > 0.0F)) {
            return Err("mesh group '" + group + "' has a vertex without joint weights");
        }
        for (usize influence = vertex * 4; influence < (vertex * 4) + 4; ++influence) {
            if (joint_rows[influence] < 0) {
                return Err("mesh group '" + group + "' has a negative joint index");
            }
            skin.joints.push_back(static_cast<u32>(joint_rows[influence]));
            skin.weights.push_back(weight_rows[influence] / sum);
        }
    }
    return Ok(unit);
}

bool hasSkin(const geometry::PrimitiveAttrBuffer &buffer) {
    const auto &streams = buffer.attributeBuffer();
    return streams.count(VertexAttrTag(VertexAttrTag::JointIndex)) != 0 &&
           streams.count(VertexAttrTag(VertexAttrTag::JointWeight)) != 0;
}

Result<Unit, std::string> appendStream(const geometry::PrimitiveAttrBuffer &buffer, const VertexAttrTag &tag, u32 width,
                                       usize count, std::vector<f32> &stream, const std::string &group) {
    const auto found = buffer.attributeBuffer().find(tag);
    if (found == buffer.attributeBuffer().end() || found->second.size() != count || found->second.elemNum() != width) {
        return Err("mesh group '" + group + "' lacks a " + std::to_string(width) + "-float stream for every vertex");
    }
    const usize offset = stream.size();
    stream.resize(offset + (count * width));
    std::memcpy(stream.data() + offset, found->second.data(), count * width * sizeof(f32));
    return Ok(unit);
}

/// Every mesh group with triangles becomes a section; the group's own buffers are its vertex range.
Result<BuiltMesh, std::string> buildMesh(const geometry::SurfaceMesh &mesh) {
    std::vector<std::string> names;
    for (const auto &[name, group] : mesh.meshGroups()) {
        names.push_back(name);
    }
    std::sort(names.begin(), names.end());
    BuiltMesh built;
    render::StaticMeshData &data = *built.data;
    for (const std::string &name : names) {
        const geometry::SurfaceMeshAttrBuffer &buffer = mesh.attributeBuffer(name);
        const std::vector<int> &indices = buffer.indexBuffer();
        if (indices.empty()) {
            continue;
        }
        const auto positions = buffer.attributeBuffer().find(VertexAttrTag(VertexAttrTag::Position));
        if (positions == buffer.attributeBuffer().end()) {
            return Err("mesh group '" + name + "' has no positions");
        }
        const usize count = positions->second.size();
        const render::GeometrySection section{static_cast<u32>(data.indices.size()), static_cast<u32>(indices.size()),
                                              data.vertexCount()};
        const std::array<std::tuple<VertexAttrTag::Kind, u32, std::vector<f32> *>, 3> streams{{
            {VertexAttrTag::Position, 3, &data.positions},
            {VertexAttrTag::Normal, 3, &data.normals},
            {VertexAttrTag::UV2, 2, &data.uvs},
        }};
        for (const auto &[kind, width, stream] : streams) {
            auto appended = appendStream(buffer, VertexAttrTag(kind), width, count, *stream, name);
            if (!appended) {
                return Err(std::move(appended).unwrap_err());
            }
        }
        if (built.sections.empty() && hasSkin(buffer)) {
            built.skin = std::make_shared<render::SkinStreams>();
        }
        if ((built.skin != nullptr) != hasSkin(buffer)) {
            return Err("mesh group '" + name + "' differs from the mesh's other groups in having joint influences");
        }
        if (built.skin != nullptr) {
            auto skinned = appendSkin(buffer, count, *built.skin, name);
            if (!skinned) {
                return Err(std::move(skinned).unwrap_err());
            }
        }
        for (const int index : indices) {
            if (index < 0 || static_cast<usize>(index) >= count) {
                return Err("mesh group '" + name + "' indexes past its vertices");
            }
            data.indices.push_back(static_cast<u32>(index));
        }
        built.sections.push_back(section);
        built.groups.push_back(name);
    }
    if (!built.sections.empty()) {
        auto tangents = render::generateTangents(data, built.sections);
        if (!tangents) {
            return Err(std::move(tangents).unwrap_err());
        }
    }
    return Ok(std::move(built));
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

Option<render::RenderProxyHandle> SceneRenderBridge::proxy(const Primitive3f *component) const {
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

render::ProxyFlags SceneRenderBridge::proxyFlags(const Primitive3f &component) const {
    const render::ProxyFlags flags = render::RenderProxyDesc{}.flags | render::ProxyFlags::Selectable;
    for (const utils::Transform3f *node = &component; node != nullptr; node = node->parent()) {
        if (selection_.count(node) != 0) {
            return flags | render::ProxyFlags::Selected;
        }
    }
    return flags;
}

void SceneRenderBridge::addObject(Object *object) {
    object->geometries().visit([this, object](auto *component) { addComponent(component, object); });
    for (Object *child : object->objects()) {
        addObject(child);
    }
}

void SceneRenderBridge::removeObject(Object *object) {
    object->geometries().visit([this](auto *component) { removeComponent(component); });
    for (Object *child : object->objects()) {
        removeObject(child);
    }
}

template <typename Component> void SceneRenderBridge::addComponent(Component *component, Object *owner) {
    const auto [found, inserted] = components_.try_emplace(component);
    if (!inserted) {
        return;
    }
    ComponentEntry *entry = &found->second;
    entry->component = component;
    entry->owner = owner;
    entry->mesh = [component]() -> std::shared_ptr<const geometry::SurfaceMesh> { return component->getMesh(); };
    entry->skin = [component]() -> const SkinComponent * { return component->getSkin(); };
    entry->materials = &component->materials();
    utils::EventBundle::connect<MeshRefresh>(component, this,
                                             [entry](const MeshRefresh &) { entry->geometry_dirty = true; });
    utils::EventBundle::connect<MaterialUpdate>(component, this,
                                                [entry](const MaterialUpdate &) { entry->materials_dirty = true; });
    utils::EventBundle::connect<geometry::SurfaceMesh::TopologyUpdate>(
        component, this, [entry](const geometry::SurfaceMesh::TopologyUpdate &) { entry->geometry_dirty = true; });
    utils::EventBundle::connect<geometry::SurfaceMesh::AttributeUpdate>(
        component, this, [entry](const geometry::SurfaceMesh::AttributeUpdate &) { entry->geometry_dirty = true; });
    utils::EventBundle::connect<Primitive3f::TransformUpdate>(
        component, this, [entry](const Primitive3f::TransformUpdate &) { entry->transform_dirty = true; });
}

void SceneRenderBridge::removeComponent(Primitive3f *component) {
    const auto found = components_.find(component);
    if (found == components_.end()) {
        return;
    }
    utils::EventBundle::disconnect<MeshRefresh>(component, this);
    utils::EventBundle::disconnect<MaterialUpdate>(component, this);
    utils::EventBundle::disconnect<geometry::SurfaceMesh::TopologyUpdate>(component, this);
    utils::EventBundle::disconnect<geometry::SurfaceMesh::AttributeUpdate>(component, this);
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
        const std::shared_ptr<const geometry::SurfaceMesh> mesh = entry.mesh();
        if (mesh.get() != entry.holdings.mesh) {
            if (mesh != nullptr) {
                acquireMesh(mesh);
            }
            auto released = releaseMesh(entry.holdings.mesh);
            if (!released) {
                return released;
            }
            entry.holdings.mesh = mesh.get();
            entry.mesh_revision = 0;
        } else if (entry.geometry_dirty && mesh != nullptr) {
            meshes_.at(mesh.get()).dirty = true;
        }
        entry.geometry_dirty = false;
    }
    std::vector<render::GeometryHandle> emptied;
    auto rebuilt = rebuildMeshes(emptied);
    if (!rebuilt) {
        return rebuilt;
    }

    for (auto &[component, entry] : components_) {
        const MeshEntry *mesh = entry.holdings.mesh != nullptr ? &meshes_.at(entry.holdings.mesh) : nullptr;
        if (mesh == nullptr || !mesh->geometry) {
            entry.sections.clear();
            entry.materials_dirty = true;
        } else if (entry.materials_dirty || entry.sections_revision != mesh->revision) {
            auto sections = resolveSections(entry, *mesh);
            if (!sections) {
                return Err(std::move(sections).unwrap_err());
            }
            entry.sections = std::move(sections).unwrap();
            entry.sections_revision = mesh->revision;
            entry.materials_dirty = false;
        }
        auto synchronized = synchronizeComponent(entry, mesh, entry.sections);
        if (!synchronized) {
            return synchronized;
        }
    }
    for (const render::GeometryHandle handle : emptied) {
        auto removed = geometry_.remove(handle);
        if (!removed) {
            return removed;
        }
    }
    return Ok(unit);
}

Result<std::vector<SceneRenderBridge::SectionMaterial>, std::string>
SceneRenderBridge::resolveSections(const ComponentEntry &entry, const MeshEntry &mesh) {
    std::vector<SectionMaterial> sections;
    for (const std::string &group : mesh.groups) {
        const auto assigned = entry.materials->find(group);
        MaterialRef instance = assigned != entry.materials->end() ? assigned->second : nullptr;
        if (instance == nullptr) {
            if (default_material_ == nullptr) {
                auto loaded = asset::AssetService::load<MaterialInstance>(asset::AssetId("materials/default_lit"));
                if (!loaded) {
                    return Err("component '" + entry.component->name() + "' group '" + group +
                               "': " + loaded.unwrap_err());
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
    if (mesh == nullptr || !mesh->geometry) {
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
        const render::Geometry &geometry = geometry_.find(*mesh->geometry).unwrap().get().value;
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
            desc.geometry = *mesh->geometry;
            desc.section_materials = handles;
            desc.pose = pose.unwrap();
            desc.local_bounds = bounds;
            desc.transform = proxyTransform(entry.component->model());
            desc.flags = proxyFlags(*entry.component);
            auto added = proxies_.add(desc);
            if (!added) {
                return Err(std::move(added).unwrap_err());
            }
            held.proxy = added.unwrap();
        } else {
            if (entry.mesh_revision != mesh->revision) {
                auto set = proxies_.setGeometry(*held.proxy, *mesh->geometry, bounds, handles);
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
                auto set = proxies_.setTransform(*held.proxy, proxyTransform(entry.component->model()));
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
    const SkinComponent *skin = entry.skin();
    const u32 joints = skin != nullptr ? skin->jointCount() : geometry.jointCount();
    if (joints < geometry.jointCount()) {
        return Err("skin '" + skin->name() + "' has " + std::to_string(joints) + " joints but the mesh weights " +
                   std::to_string(geometry.jointCount()));
    }
    std::vector<f32> bones(static_cast<usize>(joints) * 16);
    // glTF joint matrix: inverse(mesh world) * joint world * inverse bind. The proxy transform applies the mesh's
    // world transform, so without the first factor the shared ancestors would apply twice.
    const Eigen::Matrix4f mesh_from_world =
        skin != nullptr ? Eigen::Matrix4f(entry.component->model().inverse()) : Eigen::Matrix4f::Identity();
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

void SceneRenderBridge::acquireMesh(const std::shared_ptr<const geometry::SurfaceMesh> &mesh) {
    MeshEntry &entry = meshes_[mesh.get()];
    if (entry.mesh == nullptr) {
        entry.mesh = mesh;
    }
    ++entry.users;
}

Result<Unit, std::string> SceneRenderBridge::releaseMesh(const geometry::SurfaceMesh *mesh) {
    if (mesh == nullptr) {
        return Ok(unit);
    }
    const auto found = meshes_.find(mesh);
    if (found == meshes_.end()) {
        return Err("scene render bridge releases a mesh it does not hold");
    }
    if (--found->second.users > 0) {
        return Ok(unit);
    }
    if (found->second.geometry) {
        auto removed = geometry_.remove(*found->second.geometry);
        if (!removed) {
            return removed;
        }
    }
    meshes_.erase(found);
    return Ok(unit);
}

Result<Unit, std::string> SceneRenderBridge::rebuildMeshes(std::vector<render::GeometryHandle> &emptied) {
    for (auto &[key, entry] : meshes_) {
        if (!entry.dirty) {
            continue;
        }
        auto built = buildMesh(*entry.mesh);
        if (!built) {
            return Err(std::move(built).unwrap_err());
        }
        BuiltMesh mesh = std::move(built).unwrap();
        entry.groups = std::move(mesh.groups);
        ++entry.revision;
        entry.dirty = false;
        if (mesh.sections.empty()) {
            if (entry.geometry) {
                emptied.push_back(*entry.geometry);
                entry.geometry.reset();
            }
            continue;
        }
        render::GeometryDesc desc;
        desc.kind = mesh.skin != nullptr ? render::GeometryKind::SkinnedMesh : render::GeometryKind::StaticMesh;
        desc.mesh = std::move(mesh.data);
        desc.sections = std::move(mesh.sections);
        desc.skin = std::move(mesh.skin);
        if (entry.geometry) {
            auto set = geometry_.set(*entry.geometry, desc);
            if (!set) {
                return set;
            }
        } else {
            auto added = geometry_.add(desc);
            if (!added) {
                return Err(std::move(added).unwrap_err());
            }
            entry.geometry = added.unwrap();
        }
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
    std::unordered_map<const geometry::SurfaceMesh *, usize> mesh_users;
    std::unordered_map<std::string, usize> material_users;
    usize proxies = 0;
    const auto count = [&](const Holdings &holdings) {
        if (holdings.mesh != nullptr) {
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
        if (mesh == meshes_.end() || !mesh->second.geometry) {
            return Err(name + " has a proxy without geometry");
        }
        auto proxy = proxies_.find(*entry.holdings.proxy);
        if (!proxy) {
            return Err(name + " holds a removed proxy");
        }
        if (proxy.unwrap().get().geometry != *mesh->second.geometry ||
            proxy.unwrap().get().sections.count != mesh->second.groups.size() ||
            entry.holdings.materials.size() != mesh->second.groups.size()) {
            return Err(name + " has a proxy that disagrees with its mesh");
        }
        const bool skinned =
            geometry_.find(*mesh->second.geometry).unwrap().get().value.kind == render::GeometryKind::SkinnedMesh;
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
    usize geometries = 0;
    for (const auto &[key, entry] : meshes_) {
        if (entry.mesh.get() != key || entry.users == 0 || entry.users != mesh_users[key]) {
            return Err("scene render bridge holds a mesh with a wrong user count");
        }
        if (entry.geometry) {
            ++geometries;
            if (!geometry_.contains(*entry.geometry)) {
                return Err("scene render bridge mesh names a removed geometry");
            }
        }
    }
    for (const auto &[key, entry] : material_rows_) {
        if (entry.users == 0 || entry.users != material_users[key] || !materials_.contains(entry.handle)) {
            return Err("scene render bridge holds a material with a wrong user count");
        }
    }
    if (mesh_users.size() != meshes_.size() || material_users.size() != material_rows_.size() ||
        proxies != proxies_.size() || geometries != geometry_.size() || material_rows_.size() != materials_.size()) {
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
