#include "scene/render_tables.h"

#include "asset/asset_service.h"
#include "render/frame/frame_feature.h"

#include <algorithm>

namespace vernon {
namespace {

using render::material::MaterialInstance;

render::GeometryDesc geometryDesc(const render::Geometry &geometry) {
    return render::GeometryDesc{geometry.kind, geometry.mesh, geometry.usage, geometry.terrain};
}

std::string contentKey(const MaterialInstance &instance) {
    return instance.material().id().string() + "\n" + instance.parameters().dump();
}

} // namespace

void RenderTables::add(Item item) { entries_.try_emplace(item); }

void RenderTables::remove(Item item) {
    const auto found = entries_.find(item);
    if (found == entries_.end()) {
        return;
    }
    retired_.push_back(std::move(found->second.holdings));
    entries_.erase(found);
}

void RenderTables::markMaterials(Item item) {
    const auto found = entries_.find(item);
    if (found != entries_.end()) {
        found->second.materials_dirty = true;
    }
}

void RenderTables::markMoved(Item item) {
    const auto found = entries_.find(item);
    if (found != entries_.end()) {
        found->second.transform_dirty = true;
    }
}

Option<render::RenderProxyHandle> RenderTables::proxy(Item item) const {
    const auto found = entries_.find(item);
    return found != entries_.end() ? found->second.holdings.proxy : std::nullopt;
}

Option<RenderTables::Item> RenderTables::itemAt(u32 object_id) const {
    const u32 id = object_id & ~render::selected_object_bit;
    if (id == 0) {
        return std::nullopt;
    }
    for (const auto &[item, entry] : entries_) {
        if (entry.holdings.proxy && entry.holdings.proxy->index + 1 == id) {
            return item;
        }
    }
    return std::nullopt;
}

render::ProxyFlags RenderTables::proxyFlags(Item item) const {
    const render::ProxyFlags flags = render::RenderProxyDesc{}.flags | render::ProxyFlags::Selectable;
    return item.source->selected(item.id) ? flags | render::ProxyFlags::Selected : flags;
}

Result<Unit, std::string> RenderTables::synchronize() {
    while (!retired_.empty()) {
        const Holdings holdings = std::move(retired_.back());
        retired_.pop_back();
        auto released = release(holdings);
        if (!released) {
            return released;
        }
    }
    for (auto &[item, entry] : entries_) {
        MeshHandle mesh = item.source->mesh(item.id);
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
        entry.holdings.mesh = std::move(mesh);
        entry.mesh_revision = 0;
    }
    auto mirrored = mirrorMeshes();
    if (!mirrored) {
        return mirrored;
    }

    for (auto &[item, entry] : entries_) {
        const MeshEntry *mesh = entry.holdings.mesh.valid() ? &meshes_.at(entry.holdings.mesh) : nullptr;
        if (mesh == nullptr) {
            entry.sections.clear();
            entry.materials_dirty = true;
        } else if (entry.materials_dirty || entry.sections_revision != mesh->source_revision) {
            auto sections = resolveSections(item, entry.holdings.mesh.row().unwrap().get().value);
            if (!sections) {
                return Err(std::move(sections).unwrap_err());
            }
            entry.sections = std::move(sections).unwrap();
            entry.sections_revision = mesh->source_revision;
            entry.materials_dirty = false;
        }
        auto synchronized = synchronizeEntry(item, entry, mesh);
        if (!synchronized) {
            return synchronized;
        }
    }
    return Ok(unit);
}

Result<std::vector<RenderTables::SectionMaterial>, std::string>
RenderTables::resolveSections(Item item, const render::Geometry &geometry) {
    std::vector<SectionMaterial> sections;
    const SlotMaterials &materials = item.source->materials(item.id);
    for (const render::GeometrySection &section : geometry.sections) {
        const u32 slot = section.slot;
        const auto assigned = materials.find(slot);
        MaterialRef instance = assigned != materials.end() ? assigned->second : nullptr;
        if (instance == nullptr) {
            if (default_material_ == nullptr) {
                auto loaded = asset::AssetService::load<MaterialInstance>(asset::AssetId("materials/default_lit"));
                if (!loaded) {
                    return Err(item.source->describe(item.id) + " slot " + std::to_string(slot) + ": " +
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

Result<Unit, std::string> RenderTables::synchronizeEntry(Item item, Entry &entry, const MeshEntry *mesh) {
    Holdings &held = entry.holdings;
    const std::vector<SectionMaterial> &sections = entry.sections;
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
        auto pose = currentPose(item, entry, geometry);
        if (!pose) {
            return Err(item.source->describe(item.id) + ": " + pose.unwrap_err());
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
            desc.transform = item.source->transform(item.id);
            desc.flags = proxyFlags(item);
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
                auto set = proxies_.setTransform(*held.proxy, item.source->transform(item.id));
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
            const render::ProxyFlags flags = proxyFlags(item);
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
RenderTables::currentPose(Item item, const Entry &entry, const render::Geometry &geometry) const {
    if (geometry.kind != render::GeometryKind::SkinnedMesh) {
        return Ok(std::shared_ptr<const render::SkinPose>());
    }
    auto joints = item.source->joints(item.id, geometry.jointCount());
    if (!joints) {
        return Err(std::move(joints).unwrap_err());
    }
    const Option<std::vector<Eigen::Matrix4f>> &matrices = joints.unwrap();
    const usize count = matrices ? matrices->size() : geometry.jointCount();
    std::vector<f32> bones(count * 16);
    for (usize joint = 0; joint < count; ++joint) {
        const Eigen::Matrix<f32, 4, 4, Eigen::RowMajor> bone =
            matrices ? (*matrices)[joint] : Eigen::Matrix4f::Identity();
        std::copy_n(bone.data(), 16, bones.begin() + static_cast<std::ptrdiff_t>(joint * 16));
    }
    if (entry.pose != nullptr && entry.pose->bones == bones) {
        return Ok(entry.pose);
    }
    return Ok(std::shared_ptr<const render::SkinPose>(std::make_shared<render::SkinPose>(render::SkinPose{bones})));
}

Result<Unit, std::string> RenderTables::release(const Holdings &holdings) {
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

Result<Unit, std::string> RenderTables::acquireMesh(const MeshHandle &mesh) {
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

Result<Unit, std::string> RenderTables::releaseMesh(const MeshHandle &mesh) {
    if (!mesh.valid()) {
        return Ok(unit);
    }
    const auto found = meshes_.find(mesh);
    if (found == meshes_.end()) {
        return Err("render tables release a mesh they do not hold");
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

Result<Unit, std::string> RenderTables::mirrorMeshes() {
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

Result<Unit, std::string> RenderTables::acquireMaterial(const SectionMaterial &material) {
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

Result<Unit, std::string> RenderTables::releaseMaterial(const std::string &key) {
    const auto found = material_rows_.find(key);
    if (found == material_rows_.end()) {
        return Err("render tables release a material they do not hold");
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

Result<Unit, std::string> RenderTables::validate() const {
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
    for (const auto &[item, entry] : entries_) {
        count(entry.holdings);
        if (!entry.holdings.proxy) {
            continue;
        }
        const std::string name = item.source->describe(item.id);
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
            return Err("render tables hold a mesh with a wrong user count");
        }
        if (!geometry_.contains(entry.geometry)) {
            return Err("render tables' mesh names a removed geometry");
        }
    }
    for (const auto &[key, entry] : material_rows_) {
        if (entry.users == 0 || entry.users != material_users[key] || !materials_.contains(entry.handle)) {
            return Err("render tables hold a material with a wrong user count");
        }
    }
    if (mesh_users.size() != meshes_.size() || material_users.size() != material_rows_.size() ||
        proxies != proxies_.size() || meshes_.size() != geometry_.size() ||
        material_rows_.size() != materials_.size()) {
        return Err("render tables hold rows no item holds");
    }
    return Ok(unit);
}

} // namespace vernon
