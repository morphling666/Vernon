#include "scene/render_tables.h"

#include "asset/asset_service.h"
#include "render/frame/frame_feature.h"
#include "scene/render_records.h"

namespace vernon {
namespace {

using render::material::MaterialInstance;
using world::Entity;

} // namespace

RenderTables::RenderTables(world::World &world)
    : mesh_records_(world.cursor<MeshResource>()), material_records_(world.cursor<MaterialResource>()),
      drawn_(world.cursor<DrawnProxy>()) {}

Option<render::RenderProxyHandle> RenderTables::proxy(Entity entity) const {
    const auto found = drawn_entries_.find(entity);
    return found != drawn_entries_.end() ? Option<render::RenderProxyHandle>(found->second.handle) : none;
}

Option<RenderTables::Picked> RenderTables::pick(u32 object_id) const {
    const u32 id = object_id & ~render::selected_object_bit;
    if (id == 0) {
        return none;
    }
    const auto picked = proxies_.resolvePick(id - 1);
    if (!picked) {
        return none;
    }
    return Picked{slot_entities_.at(picked->first.index), picked->second};
}

render::ProxyFlags RenderTables::proxyFlags(const DrawnProxy &drawn) {
    const render::ProxyFlags flags = render::RenderProxyDesc{}.flags | render::ProxyFlags::Selectable;
    return drawn.selected ? flags | render::ProxyFlags::Selected : flags;
}

Result<Unit, std::string> RenderTables::synchronize(Source world) {
    if (!world.derives<DrawnProxy>()) {
        return Err(std::string("the world derives no render proxies; add the RenderProxies view"));
    }
    const world::Changes meshes = world.changes(mesh_records_);
    const world::Changes materials = world.changes(material_records_);
    const world::Changes drawn = world.changes(drawn_);
    // Rows of new and changed records first and rows of removed ones last, so no proxy ever names a removed row.
    std::unordered_set<Entity> reset;
    auto mirrored = mirrorMeshes(world, meshes, reset);
    if (mirrored) {
        mirrored = mirrorMaterials(world, materials);
    }
    if (mirrored) {
        mirrored = mirrorProxies(world, drawn, reset);
    }
    if (mirrored) {
        mirrored = removeRows(meshes, materials);
    }
    if (!mirrored) {
        return mirrored;
    }
    Option<std::string> undrawn;
    world.each<UndrawnProxy>([&](Entity, const UndrawnProxy &proxy) {
        if (!undrawn) {
            undrawn = proxy.reason;
        }
    });
    if (undrawn) {
        return Err(std::move(*undrawn));
    }
    return Ok(unit);
}

Result<Unit, std::string> RenderTables::mirrorMeshes(Source world, const world::Changes &changes,
                                                     std::unordered_set<Entity> &reset) {
    for (const auto *list : {&changes.added, &changes.changed}) {
        for (const Entity entity : *list) {
            const auto record = world.get<MeshResource>(entity);
            if (!record) {
                continue;
            }
            const render::Geometry &geometry = record->get().geometry;
            const auto row = mesh_rows_.find(entity);
            if (row == mesh_rows_.end()) {
                auto added = geometry_.add(render::describe(geometry));
                if (!added) {
                    return Err(world::describe(entity) + ": " + added.unwrap_err());
                }
                mesh_rows_.emplace(entity, added.unwrap());
                continue;
            }
            const render::Geometry &current = geometry_.find(row->second).unwrap().get().value;
            // A row its record can be written into keeps its device buffers.
            auto mirrored = render::checkWrite(current, geometry)
                                ? geometry_.write(row->second, geometry.input)
                                : geometry_.set(row->second, render::describe(geometry));
            if (!mirrored) {
                return Err(world::describe(entity) + ": " + mirrored.unwrap_err());
            }
            const auto drawing = mesh_proxies_.find(entity);
            if (drawing != mesh_proxies_.end()) {
                reset.insert(drawing->second.begin(), drawing->second.end());
            }
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> RenderTables::mirrorMaterials(Source world, const world::Changes &changes) {
    for (const auto *list : {&changes.added, &changes.changed}) {
        for (const Entity entity : *list) {
            const auto record = world.get<MaterialResource>(entity);
            if (!record) {
                continue;
            }
            const auto row = material_rows_.find(entity);
            if (row == material_rows_.end()) {
                auto added = materials_.add(record->get().instance);
                if (!added) {
                    return Err(world::describe(entity) + ": " + added.unwrap_err());
                }
                material_rows_.emplace(entity, added.unwrap());
                continue;
            }
            auto set = materials_.set(row->second, record->get().instance);
            if (!set) {
                return Err(world::describe(entity) + ": " + set.unwrap_err());
            }
        }
    }
    return Ok(unit);
}

Result<std::vector<render::MaterialInstanceHandle>, std::string> RenderTables::sectionRows(const DrawnProxy &drawn) {
    std::vector<render::MaterialInstanceHandle> rows;
    for (const Entity material : drawn.section_materials) {
        if (material.valid()) {
            rows.push_back(material_rows_.at(material));
            continue;
        }
        if (!default_material_) {
            auto loaded = asset::AssetService::load<MaterialInstance>(asset::AssetId("materials/default_lit"));
            if (!loaded) {
                return Err("the default lit material: " + loaded.unwrap_err());
            }
            auto added = materials_.add(loaded.unwrap().shared());
            if (!added) {
                return Err(std::move(added).unwrap_err());
            }
            default_material_ = added.unwrap();
        }
        rows.push_back(*default_material_);
    }
    return Ok(std::move(rows));
}

Result<Unit, std::string> RenderTables::mirrorProxies(Source world, const world::Changes &changes,
                                                      const std::unordered_set<Entity> &reset) {
    for (const Entity entity : changes.removed) {
        const auto found = drawn_entries_.find(entity);
        if (found == drawn_entries_.end()) {
            continue;
        }
        auto removed = proxies_.remove(found->second.handle);
        if (!removed) {
            return removed;
        }
        slot_entities_.erase(found->second.handle.index);
        const auto drawing = mesh_proxies_.find(found->second.drawn.mesh);
        drawing->second.erase(entity);
        if (drawing->second.empty()) {
            mesh_proxies_.erase(drawing);
        }
        drawn_entries_.erase(found);
    }

    std::unordered_set<Entity> updated;
    const auto update = [&](Entity entity, const DrawnProxy &drawn) -> Result<Unit, std::string> {
        updated.insert(entity);
        const render::GeometryHandle geometry = mesh_rows_.at(drawn.mesh);
        const auto found = drawn_entries_.find(entity);
        if (found == drawn_entries_.end()) {
            auto rows = sectionRows(drawn);
            if (!rows) {
                return Err(std::move(rows).unwrap_err());
            }
            render::RenderProxyDesc desc;
            desc.geometry = geometry;
            desc.section_materials = std::move(rows).unwrap();
            desc.kind_data = drawn.kind_data;
            desc.local_bounds = drawn.local_bounds;
            desc.transform = drawn.transform;
            desc.instances = drawn.instances;
            desc.flags = proxyFlags(drawn);
            auto added = proxies_.add(desc);
            if (!added) {
                return Err(world::describe(entity) + ": " + added.unwrap_err());
            }
            slot_entities_[added.unwrap().index] = entity;
            mesh_proxies_[drawn.mesh].insert(entity);
            drawn_entries_.emplace(entity, DrawnEntry{added.unwrap(), drawn});
            return Ok(unit);
        }
        DrawnEntry &entry = found->second;
        const render::RenderProxyHandle handle = entry.handle;
        const DrawnProxy &held = entry.drawn;
        if (held.mesh != drawn.mesh) {
            const auto drawing = mesh_proxies_.find(held.mesh);
            drawing->second.erase(entity);
            if (drawing->second.empty()) {
                mesh_proxies_.erase(drawing);
            }
            mesh_proxies_[drawn.mesh].insert(entity);
        }
        Result<Unit, std::string> set = Ok(unit);
        if (held.mesh != drawn.mesh || reset.count(entity) != 0 ||
            held.section_materials.size() != drawn.section_materials.size()) {
            auto rows = sectionRows(drawn);
            if (!rows) {
                return Err(std::move(rows).unwrap_err());
            }
            set = proxies_.setGeometry(handle, geometry, drawn.local_bounds, rows.unwrap());
        } else if (held.section_materials != drawn.section_materials) {
            auto rows = sectionRows(drawn);
            if (!rows) {
                return Err(std::move(rows).unwrap_err());
            }
            for (usize section = 0; set && section < drawn.section_materials.size(); ++section) {
                if (held.section_materials[section] != drawn.section_materials[section]) {
                    set = proxies_.setSectionMaterial(handle, static_cast<u32>(section), rows.unwrap()[section]);
                }
            }
        }
        if (set && held.transform != drawn.transform) {
            set = proxies_.setTransform(handle, drawn.transform);
        }
        if (set && held.instances != drawn.instances) {
            set = proxies_.setInstances(handle, drawn.instances);
        }
        if (set && held.kind_data != drawn.kind_data) {
            set = proxies_.setKindData(handle, drawn.kind_data, drawn.local_bounds);
        }
        if (set && held.selected != drawn.selected) {
            set = proxies_.setFlags(handle, proxyFlags(drawn));
        }
        if (!set) {
            return Err(world::describe(entity) + ": " + set.unwrap_err());
        }
        entry.drawn = drawn;
        return Ok(unit);
    };
    for (const auto *list : {&changes.added, &changes.changed}) {
        for (const Entity entity : *list) {
            const auto drawn = world.get<DrawnProxy>(entity);
            if (!drawn) {
                continue;
            }
            auto applied = update(entity, drawn->get());
            if (!applied) {
                return applied;
            }
        }
    }
    for (const Entity entity : reset) {
        const auto found = drawn_entries_.find(entity);
        if (found == drawn_entries_.end() || updated.count(entity) != 0) {
            continue;
        }
        auto rows = sectionRows(found->second.drawn);
        if (!rows) {
            return Err(std::move(rows).unwrap_err());
        }
        const DrawnProxy &held = found->second.drawn;
        auto set =
            proxies_.setGeometry(found->second.handle, mesh_rows_.at(held.mesh), held.local_bounds, rows.unwrap());
        if (!set) {
            return Err(world::describe(entity) + ": " + set.unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> RenderTables::removeRows(const world::Changes &meshes, const world::Changes &materials) {
    for (const Entity entity : meshes.removed) {
        const auto row = mesh_rows_.find(entity);
        if (row == mesh_rows_.end()) {
            continue;
        }
        auto removed = geometry_.remove(row->second);
        if (!removed) {
            return removed;
        }
        mesh_rows_.erase(row);
    }
    for (const Entity entity : materials.removed) {
        const auto row = material_rows_.find(entity);
        if (row == material_rows_.end()) {
            continue;
        }
        auto removed = materials_.remove(row->second);
        if (!removed) {
            return removed;
        }
        material_rows_.erase(row);
    }
    return Ok(unit);
}

Result<Unit, std::string> RenderTables::validate(world::World &world) const {
    for (auto valid : {proxies_.validate(), geometry_.validate(), materials_.validate(), validateProxies(world)}) {
        if (!valid) {
            return valid;
        }
    }
    usize mesh_records = 0;
    usize material_records = 0;
    usize drawn = 0;
    Result<Unit, std::string> valid = Ok(unit);
    const auto fail = [&](std::string message) {
        if (valid) {
            valid = Err(std::move(message));
        }
    };
    Mesh::each(world, [&](const Mesh &mesh) {
        ++mesh_records;
        const auto row = mesh_rows_.find(mesh.entity());
        if (row == mesh_rows_.end() || !geometry_.contains(row->second)) {
            fail(world::describe(mesh.entity()) + " is a mesh record without a geometry row");
        }
    });
    Material::each(world, [&](const Material &material) {
        ++material_records;
        const auto row = material_rows_.find(material.entity());
        if (row == material_rows_.end() || materials_.find(row->second).unwrap().get().value != material.instance()) {
            fail(world::describe(material.entity()) + " is a material record without its material row");
        }
    });
    world.each<DrawnProxy>([&](Entity entity, const DrawnProxy &record) {
        ++drawn;
        const auto found = drawn_entries_.find(entity);
        if (found == drawn_entries_.end()) {
            fail(world::describe(entity) + " draws no proxy");
            return;
        }
        const auto proxy = proxies_.find(found->second.handle);
        const auto row = mesh_rows_.find(record.mesh);
        if (!proxy || row == mesh_rows_.end() || proxy->get().geometry != row->second ||
            proxy->get().sections.count != record.section_materials.size() ||
            proxy->get().kind_data != record.kind_data || proxy->get().transform != record.transform ||
            proxy->get().instances != record.instances || proxyFlags(record) != proxy->get().flags) {
            fail(world::describe(entity) + " has a proxy that disagrees with what it draws");
            return;
        }
        for (usize section = 0; section < record.section_materials.size(); ++section) {
            const Entity material = record.section_materials[section];
            const auto material_row = material_rows_.find(material);
            const Option<render::MaterialInstanceHandle> expected =
                material.valid() ? (material_row != material_rows_.end()
                                        ? Option<render::MaterialInstanceHandle>(material_row->second)
                                        : none)
                                 : default_material_;
            const auto section_row = proxies_.sectionMaterial(found->second.handle, static_cast<u32>(section));
            if (!expected || !section_row || *section_row != *expected) {
                fail(world::describe(entity) + " section " + std::to_string(section) + " draws another material");
            }
        }
        const auto slot = slot_entities_.find(found->second.handle.index);
        if (slot == slot_entities_.end() || slot->second != entity) {
            fail(world::describe(entity) + " is not the entity of its proxy's slot");
        }
    });
    if (!valid) {
        return valid;
    }
    usize mesh_users = 0;
    for (const auto &[mesh, users] : mesh_proxies_) {
        mesh_users += users.size();
    }
    if (mesh_records != mesh_rows_.size() || mesh_rows_.size() != geometry_.size() ||
        material_records != material_rows_.size() ||
        materials_.size() != material_rows_.size() + (default_material_ ? 1 : 0) || drawn != drawn_entries_.size() ||
        drawn != proxies_.size() || drawn != slot_entities_.size() || drawn != mesh_users) {
        return Err(std::string("render tables hold rows or proxies the world does not"));
    }
    return Ok(unit);
}

} // namespace vernon
