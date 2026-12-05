#ifndef VERNON_RENDER_TESTS_RENDER_SCENE_OPS_H
#define VERNON_RENDER_TESTS_RENDER_SCENE_OPS_H

#include "render/scene/geometry_table.h"
#include "render/scene/mesh_geometry.h"
#include "render/scene/render_scene.h"
#include "render/scene/terrain_patch.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon::render::testing {

class ByteReader {
public:
    ByteReader(const u8 *data, usize size) : data_(data), size_(size) {}

    bool empty() const { return position_ >= size_; }
    u8 byte() { return empty() ? 0 : data_[position_++]; }
    u32 word() {
        u32 value = 0;
        for (u32 index = 0; index < 4; ++index) {
            value |= static_cast<u32>(byte()) << (8U * index);
        }
        return value;
    }
    /// Maps one byte to [-1, 1].
    f32 unit() { return static_cast<f32>(byte()) / 127.5F - 1.0F; }

private:
    const u8 *data_;
    usize size_;
    usize position_{};
};

/// `mesh` with the corner columns every geometry kind reads: normals +z, tangents whose u runs along +x, uv0 zero.
inline geometry::SurfaceMesh withCornerColumns(geometry::SurfaceMesh mesh) {
    namespace attributes = geometry::attributes;
    geometry::MeshAttributes &columns = mesh.attributes();
    columns.writable(attributes::normal)
        .expect("normals are a corner column")
        .get()
        .assign(mesh.cornerCount(), Eigen::Vector3f::UnitZ());
    columns.writable(attributes::tangent)
        .expect("tangents are a corner column")
        .get()
        .assign(mesh.cornerCount(), Eigen::Vector4f(1.0F, 0.0F, 0.0F, 1.0F));
    columns.writable(attributes::uv0).expect("uv0 is a corner column");
    return mesh;
}

/// One triangle at x..x+1 in material slot 0, plus an undrawn fourth point at (9, 9, 9).
inline geometry::SurfaceMesh triangleMesh(f32 x) {
    return withCornerColumns(
        geometry::SurfaceMesh::fromPolygons({{x, 0, 0}, {x + 1, 0, 0}, {x, 1, 0}, {9, 9, 9}}, {3},
                                            {geometry::PointIndex(0), geometry::PointIndex(1), geometry::PointIndex(2)})
            .expect("one triangle"));
}

inline GeometryDesc triangleGeometry(f32 x, GeometryUsage usage = GeometryUsage::Static) {
    return meshGeometry(std::make_shared<const geometry::SurfaceMesh>(triangleMesh(x)), usage);
}

/// Joint indices and weights per point, the weights divided by their sum as producers do.
inline void addInfluences(ByteReader &reader, geometry::SurfaceMesh &mesh) {
    namespace attributes = geometry::attributes;
    std::vector<Eigen::Vector4i> &joints =
        mesh.attributes().writable(attributes::joint_indices).expect("joints are a point column").get();
    std::vector<Eigen::Vector4f> &weights =
        mesh.attributes().writable(attributes::joint_weights).expect("weights are a point column").get();
    for (u32 point = 0; point < mesh.pointCount(); ++point) {
        Eigen::Vector4f weight;
        for (u32 influence = 0; influence < 4; ++influence) {
            weight[influence] = static_cast<f32>(reader.byte() % 4U);
            joints[point][influence] = reader.byte() % 6;
        }
        if (weight.sum() == 0.0F) {
            weight[0] = 1.0F;
        }
        weights[point] = weight / weight.sum();
    }
}

/// The distinct material slots of the mesh's faces, which are its sections.
inline usize sectionCount(const geometry::SurfaceMesh &mesh) {
    const auto slots = mesh.attributes().get(geometry::attributes::material_slot);
    if (!slots) {
        return mesh.faceCount() == 0 ? 0 : 1;
    }
    std::vector<u32> distinct = slots->get();
    std::sort(distinct.begin(), distinct.end());
    return static_cast<usize>(std::unique(distinct.begin(), distinct.end()) - distinct.begin());
}

/// A valid mesh of three to eight points and one to four triangles over distinct points, each in one of three material
/// slots, with drawn uvs; static, dynamic or skinned.
inline GeometryDesc geometryDesc(ByteReader &reader) {
    namespace attributes = geometry::attributes;
    const u32 points = 3U + reader.byte() % 6U;
    std::vector<Eigen::Vector3f> positions;
    for (u32 point = 0; point < points; ++point) {
        positions.emplace_back(reader.unit(), reader.unit(), reader.unit());
    }
    const u32 triangles = 1U + reader.byte() % 4U;
    std::vector<geometry::PointIndex> corners;
    for (u32 triangle = 0; triangle < triangles; ++triangle) {
        const u32 a = reader.byte() % points;
        const u32 b = (a + 1U + reader.byte() % (points - 1U)) % points;
        u32 c = reader.byte() % points;
        while (c == a || c == b) {
            c = (c + 1U) % points;
        }
        corners.insert(corners.end(), {geometry::PointIndex(a), geometry::PointIndex(b), geometry::PointIndex(c)});
    }
    geometry::SurfaceMesh mesh = withCornerColumns(
        geometry::SurfaceMesh::fromPolygons(std::move(positions), std::vector<u32>(triangles, 3U), corners)
            .expect("triangles over distinct points"));
    for (Eigen::Vector2f &uv : mesh.attributes().writable(attributes::uv0).expect("uv0 is a corner column").get()) {
        uv = {reader.unit(), reader.unit()};
    }
    for (u32 &slot :
         mesh.attributes().writable(attributes::material_slot).expect("material slots are a face column").get()) {
        slot = reader.byte() % 3U;
    }
    GeometryDesc desc{staticMeshKind(), nullptr, GeometryUsage::Static};
    switch (reader.byte() % 3U) {
    case 0:
        desc.kind = skinnedMeshKind();
        addInfluences(reader, mesh);
        break;
    case 1:
        desc.usage = GeometryUsage::Dynamic;
        break;
    default:
        break;
    }
    desc.input = meshInput(std::make_shared<const geometry::SurfaceMesh>(std::move(mesh)));
    return desc;
}

/// The mesh of a mesh kind's description; null for the other kinds.
inline std::shared_ptr<const geometry::SurfaceMesh> descMesh(const GeometryDesc &desc) {
    const auto *input = dynamic_cast<const MeshInput *>(desc.input.get());
    return input != nullptr ? input->mesh : nullptr;
}

/// Cube face `face` of six: an axis-aligned frame with a x b = normal.
inline Eigen::Matrix3d cubeFace(u32 face) {
    const Eigen::Vector3d normal = Eigen::Vector3d::Unit(face % 3) * (face < 3 ? 1.0 : -1.0);
    const Eigen::Vector3d a = Eigen::Vector3d::Unit((face + 1) % 3);
    Eigen::Matrix3d frame;
    frame << a, normal.cross(a), normal;
    return frame;
}

/// A valid patch of one to four cells per side within one cube face, at planet or unit scale, on a sphere or a plane.
inline TerrainPatch terrainPatch(ByteReader &reader) {
    TerrainPatch patch;
    patch.face = cubeFace(reader.byte() % 6U);
    patch.resolution = 1U + reader.byte() % 4U;
    patch.extent = std::ldexp(1.0, -static_cast<i32>(reader.byte() % 8U));
    patch.center = Eigen::Vector2d(reader.unit(), reader.unit()) * (1.0 - (patch.extent / 2.0));
    patch.radius = (reader.byte() & 1U) != 0U ? 6.4e6 : 10.0;
    patch.surface = (reader.byte() & 1U) != 0U ? TerrainSurface::Plane : TerrainSurface::Sphere;
    const u32 side = patch.resolution + 1;
    for (u32 vertex = 0; vertex < side * side; ++vertex) {
        patch.heights.push_back(reader.unit() * 4.0F);
    }
    for (u32 cell = 0; cell < patch.resolution * patch.resolution; ++cell) {
        patch.layer_weights.push_back({reader.byte(), reader.byte(), reader.byte(), reader.byte()});
    }
    patch.skirt_depth = static_cast<f32>(reader.byte() % 4U);
    return patch;
}

/// A mesh row as `geometryDesc` makes, or in one of four a terrain patch.
inline GeometryDesc tableRowDesc(ByteReader &reader) {
    if (reader.byte() % 4U != 0U) {
        return geometryDesc(reader);
    }
    return terrainGeometry(std::make_shared<const TerrainPatch>(terrainPatch(reader)));
}

inline usize sectionCount(const GeometryDesc &desc) {
    const std::shared_ptr<const geometry::SurfaceMesh> mesh = descMesh(desc);
    return mesh != nullptr ? sectionCount(*mesh) : 1;
}

/// The mesh of `geometry` with moved positions and uvs, on the same topology.
inline std::shared_ptr<const geometry::SurfaceMesh> rewrittenMesh(ByteReader &reader, const Geometry &geometry) {
    namespace attributes = geometry::attributes;
    geometry::SurfaceMesh mesh = *geometryMesh(geometry);
    for (Eigen::Vector3f &position :
         mesh.attributes().writable(attributes::position).expect("positions are a point column").get()) {
        position = {reader.unit(), reader.unit(), reader.unit()};
    }
    for (Eigen::Vector2f &uv : mesh.attributes().writable(attributes::uv0).expect("uv0 is a corner column").get()) {
        uv = {reader.unit(), reader.unit()};
    }
    return std::make_shared<const geometry::SurfaceMesh>(std::move(mesh));
}

/// `mesh` with one more triangle on its first three points, so its corners differ.
inline std::shared_ptr<const geometry::SurfaceMesh> regrownMesh(const geometry::SurfaceMesh &mesh) {
    geometry::SurfaceMesh grown = mesh;
    grown.addFace({geometry::PointIndex(0), geometry::PointIndex(1), geometry::PointIndex(2)})
        .expect("the first three points are distinct");
    return std::make_shared<const geometry::SurfaceMesh>(std::move(grown));
}

/// Replays a byte stream as RenderScene operations against a model of the documented semantics.
class RenderSceneOpRunner {
public:
    Result<Unit, std::string> run(const u8 *data, usize size) {
        ByteReader reader(data, size);
        while (!reader.empty()) {
            auto step = apply(reader);
            if (!step) {
                return step;
            }
            auto checked = check();
            if (!checked) {
                return checked;
            }
        }
        return consumeAndCheck();
    }

private:
    struct ModelProxy {
        RenderProxyHandle handle;
        GeometryHandle geometry;
        std::vector<MaterialInstanceHandle> sections;
        std::shared_ptr<const GeometryKindData> kind_data;
        std::shared_ptr<const GeometryKindData> previous_kind_data;
        geometry::AxisAlignedBound3f local_bounds;
        ProxyTransform transform;
        ProxyTransform previous;
        ProxyFlags flags{};
        u32 layer_mask{};
        std::vector<ProxyTransform> instances;
        std::vector<u32> pick_ids;
        ProxyDirty dirty{ProxyDirty::None};
        bool moved{};
        bool needs_settle{};
        bool reposed{};
        bool needs_pose_settle{};
        u32 section_first{};
    };

    enum class Op : u8 {
        Add,
        Remove,
        SetTransform,
        SetFlags,
        SetLayerMask,
        SetGeometry,
        SetSectionMaterial,
        SetKindData,
        SetInstances,
        Consume,
        Stale,
        Invalid,
        AddGeometry,
        RemoveGeometry,
        SetGeometryRow,
        StaleGeometry,
        InvalidGeometry,
        WriteGeometry,
        Count,
    };

    struct ModelGeometry {
        GeometryHandle handle;
        u64 revision{};
        usize sections{};
        GeometryUsage usage{};
        u64 writes{};
    };

    static constexpr usize max_proxies = 192;

    static Result<Unit, std::string> fail(const std::string &message) { return Err("RenderScene oracle: " + message); }

    static GeometryHandle geometry(ByteReader &reader) { return {reader.byte(), 1U + reader.byte()}; }
    static MaterialInstanceHandle material(ByteReader &reader) { return {reader.byte(), 1U + reader.byte()}; }

    static std::vector<MaterialInstanceHandle> sections(ByteReader &reader) {
        std::vector<MaterialInstanceHandle> materials(1U + reader.byte() % 6U);
        for (MaterialInstanceHandle &handle : materials) {
            handle = material(reader);
        }
        return materials;
    }

    static geometry::AxisAlignedBound3f bounds(ByteReader &reader) {
        const Eigen::Vector3f min(reader.unit() * 10.0F, reader.unit() * 10.0F, reader.unit() * 10.0F);
        const Eigen::Vector3f size(0.01F + static_cast<f32>(reader.byte()) * 0.1F,
                                   0.01F + static_cast<f32>(reader.byte()) * 0.1F,
                                   0.01F + static_cast<f32>(reader.byte()) * 0.1F);
        return {min, min + size};
    }

    static ProxyTransform transform(ByteReader &reader) {
        ProxyTransform result;
        // Planet-scale translations exercise the f64 world-bounds center.
        const f64 range = (reader.byte() & 1U) != 0U ? 6.4e6 : 100.0;
        result.translation = Eigen::Vector3d(reader.unit(), reader.unit(), reader.unit()) * range;
        Eigen::Quaternionf rotation(reader.unit(), reader.unit(), reader.unit(), reader.unit());
        result.rotation = rotation.squaredNorm() < 1e-4F ? Eigen::Quaternionf::Identity() : rotation.normalized();
        result.scale = Eigen::Vector3f(reader.unit(), reader.unit(), reader.unit()) * 4.0F;
        for (u32 axis = 0; axis < 3; ++axis) {
            if (std::abs(result.scale[axis]) < 0.05F) {
                result.scale[axis] = 1.0F;
            }
        }
        return result;
    }

    /// None, drawing the proxy once, in one draw of five; else one to four instances.
    static std::vector<ProxyTransform> instances(ByteReader &reader) {
        std::vector<ProxyTransform> placed(reader.byte() % 5U);
        for (ProxyTransform &instance : placed) {
            instance = transform(reader);
            instance.translation = instance.translation.cwiseMax(-100.0).cwiseMin(100.0);
        }
        return placed;
    }

    static ProxyFlags flags(ByteReader &reader) { return static_cast<ProxyFlags>(reader.byte() & 0x3FU); }

    /// Null, as for a static proxy, in one draw of five; else one to four joint matrices.
    static std::shared_ptr<const SkinPose> pose(ByteReader &reader) {
        const u32 joints = reader.byte() % 5U;
        if (joints == 0) {
            return nullptr;
        }
        std::vector<f32> bones;
        for (u32 value = 0; value < joints * 16; ++value) {
            bones.push_back(reader.unit());
        }
        return std::make_shared<const SkinPose>(std::move(bones));
    }

    Option<usize> pick(ByteReader &reader) const {
        if (model_.empty()) {
            return none;
        }
        return static_cast<usize>(reader.word() % model_.size());
    }

    void mark(ModelProxy &proxy, ProxyDirty bits) { proxy.dirty = proxy.dirty | bits; }

    Result<Unit, std::string> apply(ByteReader &reader) {
        switch (static_cast<Op>(reader.byte() % static_cast<u8>(Op::Count))) {
        case Op::Add:
            return add(reader);
        case Op::Remove:
            return remove(reader);
        case Op::SetTransform: {
            const auto index = pick(reader);
            const ProxyTransform next = transform(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            if (!scene_.setTransform(proxy.handle, next)) {
                return fail("setTransform rejected a live proxy");
            }
            if (hasDirty(proxy.dirty, ProxyDirty::Added)) {
                proxy.previous = next;
            } else if (!proxy.moved) {
                proxy.previous = proxy.transform;
            }
            proxy.moved = !hasDirty(proxy.dirty, ProxyDirty::Added) || proxy.moved;
            proxy.transform = next;
            mark(proxy, ProxyDirty::Transform);
            return Ok(unit);
        }
        case Op::SetFlags: {
            const auto index = pick(reader);
            const ProxyFlags next = flags(reader);
            if (!index) {
                return Ok(unit);
            }
            if (!scene_.setFlags(model_[*index].handle, next)) {
                return fail("setFlags rejected valid flags");
            }
            model_[*index].flags = next;
            mark(model_[*index], ProxyDirty::Flags);
            return Ok(unit);
        }
        case Op::SetLayerMask: {
            const auto index = pick(reader);
            const u32 next = reader.word();
            if (!index) {
                return Ok(unit);
            }
            if (!scene_.setLayerMask(model_[*index].handle, next)) {
                return fail("setLayerMask rejected a live proxy");
            }
            model_[*index].layer_mask = next;
            mark(model_[*index], ProxyDirty::Flags);
            return Ok(unit);
        }
        case Op::SetGeometry: {
            const auto index = pick(reader);
            const GeometryHandle next_geometry = geometry(reader);
            const geometry::AxisAlignedBound3f next_bounds = bounds(reader);
            const std::vector<MaterialInstanceHandle> next_sections = sections(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            if (!scene_.setGeometry(proxy.handle, next_geometry, next_bounds, next_sections)) {
                return fail("setGeometry rejected valid geometry");
            }
            proxy.geometry = next_geometry;
            proxy.local_bounds = next_bounds;
            proxy.sections = next_sections;
            mark(proxy, ProxyDirty::Geometry | ProxyDirty::Materials);
            return Ok(unit);
        }
        case Op::SetSectionMaterial: {
            const auto index = pick(reader);
            const u8 section = reader.byte();
            const MaterialInstanceHandle next = material(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            const auto result = scene_.setSectionMaterial(proxy.handle, section % 8U, next);
            if ((section % 8U < proxy.sections.size()) != result.is_ok()) {
                return fail("setSectionMaterial range check disagrees with the section count");
            }
            if (result) {
                proxy.sections[section % 8U] = next;
                mark(proxy, ProxyDirty::Materials);
            }
            return Ok(unit);
        }
        case Op::SetKindData: {
            const auto index = pick(reader);
            std::shared_ptr<const GeometryKindData> next = pose(reader);
            const geometry::AxisAlignedBound3f next_bounds = bounds(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            if (!scene_.setKindData(proxy.handle, next, next_bounds)) {
                return fail("setKindData rejected valid kind data");
            }
            if (hasDirty(proxy.dirty, ProxyDirty::Added)) {
                proxy.previous_kind_data = next;
            } else if (!proxy.reposed) {
                proxy.previous_kind_data = proxy.kind_data;
            }
            proxy.reposed = !hasDirty(proxy.dirty, ProxyDirty::Added) || proxy.reposed;
            proxy.kind_data = std::move(next);
            proxy.local_bounds = next_bounds;
            mark(proxy, ProxyDirty::KindData);
            return Ok(unit);
        }
        case Op::SetInstances:
            return setInstances(reader);
        case Op::Consume:
            return consumeAndCheck();
        case Op::Stale:
            return stale(reader);
        case Op::Invalid:
            return invalid(reader);
        case Op::AddGeometry:
            return addGeometry(reader);
        case Op::RemoveGeometry:
            return removeGeometry(reader);
        case Op::SetGeometryRow:
            return setGeometryRow(reader);
        case Op::StaleGeometry:
            return staleGeometry(reader);
        case Op::InvalidGeometry:
            return invalidGeometry(reader);
        case Op::WriteGeometry:
            return writeGeometryRow(reader);
        case Op::Count:
            break;
        }
        return Ok(unit);
    }

    Result<Unit, std::string> add(ByteReader &reader) {
        RenderProxyDesc desc;
        desc.geometry = geometry(reader);
        desc.local_bounds = bounds(reader);
        desc.section_materials = sections(reader);
        desc.kind_data = pose(reader);
        desc.transform = transform(reader);
        desc.instances = instances(reader);
        desc.flags = flags(reader);
        desc.layer_mask = reader.word();
        if (model_.size() >= max_proxies) {
            return Ok(unit);
        }
        auto handle = scene_.add(desc);
        if (!handle) {
            return fail("add rejected a valid description: " + handle.unwrap_err());
        }
        const RenderProxyHandle added = handle.unwrap();
        if (std::find(stale_.begin(), stale_.end(), added) != stale_.end()) {
            return fail("add reissued a stale handle");
        }
        ModelProxy proxy;
        proxy.handle = added;
        proxy.geometry = desc.geometry;
        proxy.sections = desc.section_materials;
        proxy.kind_data = desc.kind_data;
        proxy.previous_kind_data = desc.kind_data;
        proxy.local_bounds = desc.local_bounds;
        proxy.transform = desc.transform;
        proxy.previous = desc.transform;
        proxy.flags = desc.flags;
        proxy.layer_mask = desc.layer_mask;
        proxy.instances = desc.instances;
        proxy.pick_ids = scene_.find(added).unwrap().get().pick_ids;
        proxy.dirty = ProxyDirty::Added;
        proxy.section_first = scene_.find(added).unwrap().get().sections.first;
        model_.push_back(proxy);
        return Ok(unit);
    }

    /// The instances an instance count keeps hold their pick ids; the scene hands out the rest.
    Result<Unit, std::string> setInstances(ByteReader &reader) {
        const auto index = pick(reader);
        std::vector<ProxyTransform> next = instances(reader);
        if (!index) {
            return Ok(unit);
        }
        ModelProxy &proxy = model_[*index];
        if (!scene_.setInstances(proxy.handle, next)) {
            return fail("setInstances rejected valid instances");
        }
        const std::vector<u32> &held = scene_.find(proxy.handle).unwrap().get().pick_ids;
        const usize kept = std::min(held.size(), proxy.pick_ids.size());
        if (!std::equal(proxy.pick_ids.begin(), proxy.pick_ids.begin() + kept, held.begin())) {
            return fail("setInstances changed the pick id of a kept instance");
        }
        proxy.instances = std::move(next);
        proxy.pick_ids = held;
        mark(proxy, ProxyDirty::Instances);
        return Ok(unit);
    }

    Result<Unit, std::string> remove(ByteReader &reader) {
        const auto index = pick(reader);
        if (!index) {
            return Ok(unit);
        }
        const ModelProxy proxy = model_[*index];
        if (!scene_.remove(proxy.handle)) {
            return fail("remove rejected a live proxy");
        }
        if (!hasDirty(proxy.dirty, ProxyDirty::Added)) {
            expected_removed_.push_back(proxy.handle.index);
        }
        model_[*index] = model_.back();
        model_.pop_back();
        stale_.push_back(proxy.handle);
        return Ok(unit);
    }

    Result<Unit, std::string> stale(ByteReader &reader) {
        if (stale_.empty()) {
            return Ok(unit);
        }
        const RenderProxyHandle handle = stale_[reader.word() % stale_.size()];
        if (scene_.contains(handle) || scene_.find(handle) || scene_.sectionMaterial(handle, 0) ||
            scene_.remove(handle) || scene_.setTransform(handle, ProxyTransform{}) ||
            scene_.setFlags(handle, ProxyFlags::None) || scene_.setLayerMask(handle, 0) ||
            scene_.setSectionMaterial(handle, 0, {0, 1}) ||
            scene_.setKindData(handle, nullptr,
                               geometry::AxisAlignedBound3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones())) ||
            scene_.setInstances(handle, {})) {
            return fail("a stale handle reached a live proxy");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> invalid(ByteReader &reader) {
        RenderProxyDesc desc;
        desc.geometry = {0, 1};
        desc.section_materials = {{0, 1}};
        desc.local_bounds = geometry::AxisAlignedBound3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones());
        const u8 kind = reader.byte() % 9U;
        std::vector<f32> broken_bones(16, 0.0F);
        switch (kind) {
        case 0:
            desc.geometry = {};
            break;
        case 1:
            desc.section_materials.clear();
            break;
        case 2:
            desc.section_materials.push_back({});
            break;
        case 3:
            desc.local_bounds = geometry::AxisAlignedBound3f();
            break;
        case 4:
            desc.transform.translation.x() = std::numeric_limits<f64>::quiet_NaN();
            break;
        case 5:
            desc.transform.rotation = Eigen::Quaternionf(2.0F, 0.0F, 0.0F, 0.0F);
            break;
        case 6:
            desc.flags = static_cast<ProxyFlags>(1U << 31U);
            break;
        case 7:
            desc.instances.resize(1U + reader.byte() % 3U);
            desc.instances.back().scale.y() = 0.0F;
            break;
        default:
            // Either a partial matrix or a non-finite element.
            if ((reader.byte() & 1U) != 0U) {
                broken_bones.pop_back();
            } else {
                broken_bones[5] = std::numeric_limits<f32>::quiet_NaN();
            }
            desc.kind_data = std::make_shared<const SkinPose>(std::move(broken_bones));
            break;
        }
        const usize before = scene_.size();
        if (scene_.add(desc) || scene_.size() != before) {
            return fail("add accepted an invalid description");
        }
        if (const auto index = pick(reader)) {
            const RenderProxyHandle handle = model_[*index].handle;
            if ((kind == 4 || kind == 5) && scene_.setTransform(handle, desc.transform)) {
                return fail("setTransform accepted an invalid transform");
            }
            if (kind == 6 && scene_.setFlags(handle, desc.flags)) {
                return fail("setFlags accepted unknown bits");
            }
            if (kind <= 3 && scene_.setGeometry(handle, desc.geometry, desc.local_bounds, desc.section_materials)) {
                return fail("setGeometry accepted invalid geometry");
            }
            if (scene_.setSectionMaterial(handle, 0, {})) {
                return fail("setSectionMaterial accepted an invalid material");
            }
            if (kind == 7 && scene_.setInstances(handle, desc.instances)) {
                return fail("setInstances accepted a zero-scale instance");
            }
            if (kind == 8 && scene_.setKindData(handle, desc.kind_data, desc.local_bounds)) {
                return fail("setKindData accepted invalid kind data");
            }
        }
        return Ok(unit);
    }

    Option<usize> pickGeometry(ByteReader &reader) const {
        if (geometries_.empty()) {
            return none;
        }
        return static_cast<usize>(reader.word() % geometries_.size());
    }

    Result<Unit, std::string> addGeometry(ByteReader &reader) {
        const GeometryDesc desc = tableRowDesc(reader);
        if (geometries_.size() >= max_proxies) {
            return Ok(unit);
        }
        auto handle = geometry_.add(desc);
        if (!handle) {
            return fail("GeometryTable::add rejected a valid description: " + handle.unwrap_err());
        }
        if (std::find(stale_geometries_.begin(), stale_geometries_.end(), handle.unwrap()) != stale_geometries_.end()) {
            return fail("GeometryTable::add reissued a stale handle");
        }
        geometries_.push_back({handle.unwrap(), geometry_.find(handle.unwrap()).unwrap().get().revision,
                               sectionCount(desc), desc.usage, 0});
        return Ok(unit);
    }

    Result<Unit, std::string> removeGeometry(ByteReader &reader) {
        const auto index = pickGeometry(reader);
        if (!index) {
            return Ok(unit);
        }
        if (!geometry_.remove(geometries_[*index].handle)) {
            return fail("GeometryTable::remove rejected a live handle");
        }
        stale_geometries_.push_back(geometries_[*index].handle);
        geometries_[*index] = geometries_.back();
        geometries_.pop_back();
        return Ok(unit);
    }

    Result<Unit, std::string> setGeometryRow(ByteReader &reader) {
        const auto index = pickGeometry(reader);
        const GeometryDesc desc = tableRowDesc(reader);
        if (!index) {
            return Ok(unit);
        }
        ModelGeometry &model = geometries_[*index];
        if (!geometry_.set(model.handle, desc)) {
            return fail("GeometryTable::set rejected a valid description");
        }
        const u64 revision = geometry_.find(model.handle).unwrap().get().revision;
        if (revision <= model.revision) {
            return fail("GeometryTable::set did not advance the row revision");
        }
        model.revision = revision;
        model.sections = sectionCount(desc);
        model.usage = desc.usage;
        model.writes = 0;
        return Ok(unit);
    }

    /// A write keeps the revision and counts itself exactly on a Dynamic row; a topology change is rejected on every
    /// row.
    Result<Unit, std::string> writeGeometryRow(ByteReader &reader) {
        const auto index = pickGeometry(reader);
        if (!index) {
            return Ok(unit);
        }
        ModelGeometry &model = geometries_[*index];
        const Geometry &row = geometry_.find(model.handle).unwrap().get().value;
        if (row.kind == terrainKind()) {
            if (geometry_.write(model.handle,
                                meshInput(std::make_shared<const geometry::SurfaceMesh>(triangleMesh(0.0F))))) {
                return fail("GeometryTable::write accepted a mesh for a terrain row");
            }
            return Ok(unit);
        }
        std::shared_ptr<const geometry::SurfaceMesh> rewritten = rewrittenMesh(reader, row);
        if (geometry_.write(model.handle, meshInput(regrownMesh(*rewritten)))) {
            return fail("GeometryTable::write accepted a topology change");
        }
        const bool written = geometry_.write(model.handle, meshInput(std::move(rewritten))).is_ok();
        if (written != (model.usage == GeometryUsage::Dynamic)) {
            return fail("GeometryTable::write succeeded on a static row or failed on a dynamic one");
        }
        model.writes += written ? 1U : 0U;
        return Ok(unit);
    }

    Result<Unit, std::string> staleGeometry(ByteReader &reader) {
        if (stale_geometries_.empty()) {
            return Ok(unit);
        }
        const GeometryHandle handle = stale_geometries_[reader.word() % stale_geometries_.size()];
        const GeometryDesc desc = tableRowDesc(reader);
        if (geometry_.contains(handle) || geometry_.find(handle) || geometry_.remove(handle) ||
            geometry_.set(handle, desc) || geometry_.write(handle, desc.input)) {
            return fail("a stale geometry handle reached a live row");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> invalidGeometry(ByteReader &reader) {
        namespace attributes = geometry::attributes;
        GeometryDesc desc = geometryDesc(reader);
        geometry::SurfaceMesh mesh = *descMesh(desc);
        geometry::MeshAttributes &columns = mesh.attributes();
        if (desc.kind != skinnedMeshKind()) {
            addInfluences(reader, mesh);
        }
        const u32 drawn = mesh.cornerPoint(geometry::CornerIndex(0)).value;
        constexpr f32 infinity = std::numeric_limits<f32>::infinity();
        TerrainPatch patch = terrainPatch(reader);
        switch (reader.byte() % 18U) {
        case 0:
            desc.input = meshInput(nullptr);
            break;
        case 1:
            mesh.removeFaces(std::vector<u8>(mesh.faceCount(), 1), geometry::SurfaceMesh::Dangling::Keep)
                .expect("removing every face");
            break;
        case 2:
            columns.writable(attributes::position).unwrap().get().back().x() = infinity;
            break;
        case 3:
            columns.remove(attributes::normal.name).expect("the mesh has normals");
            break;
        case 4:
            columns.writable(attributes::normal).unwrap().get().front().y() = infinity;
            break;
        case 5:
            columns.writable(attributes::tangent).unwrap().get().back().w() = 0.0F;
            break;
        case 6:
            columns.remove(attributes::uv0.name).expect("the mesh has uvs");
            break;
        case 7:
            columns.remove(attributes::joint_weights.name).expect("the mesh has weights");
            desc.kind = skinnedMeshKind();
            break;
        case 8:
            columns.writable(attributes::joint_weights).unwrap().get()[drawn].x() += 0.5F;
            desc.kind = skinnedMeshKind();
            break;
        case 9:
            desc.kind = skinnedMeshKind();
            desc.usage = GeometryUsage::Dynamic;
            break;
        case 10:
            columns.writable(attributes::joint_indices).unwrap().get()[drawn].y() = -1;
            desc.kind = skinnedMeshKind();
            break;
        case 11:
            // Each kind takes its own input type.
            desc.kind = terrainKind();
            break;
        case 12:
            desc.input = terrainGeometry(std::make_shared<const TerrainPatch>(patch)).input;
            break;
        case 13:
            desc = terrainGeometry(nullptr);
            break;
        case 14:
            patch.heights.pop_back();
            desc = terrainGeometry(std::make_shared<const TerrainPatch>(patch));
            break;
        case 15:
            // A left-handed frame: its normal points into the sphere.
            patch.face.col(1) = -patch.face.col(1);
            desc = terrainGeometry(std::make_shared<const TerrainPatch>(patch));
            break;
        case 16:
            desc.input = nullptr;
            break;
        default:
            desc.kind = nullptr;
            break;
        }
        if (descMesh(desc) != nullptr) {
            desc.input = meshInput(std::make_shared<const geometry::SurfaceMesh>(std::move(mesh)));
        }
        const usize before = geometry_.size();
        if (geometry_.add(desc) || geometry_.size() != before) {
            return fail("GeometryTable::add accepted an invalid description");
        }
        if (const auto index = pickGeometry(reader)) {
            const ModelGeometry &model = geometries_[*index];
            if (geometry_.set(model.handle, desc) ||
                geometry_.find(model.handle).unwrap().get().revision != model.revision) {
                return fail("GeometryTable::set accepted an invalid description");
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> checkGeometry() const {
        auto valid = geometry_.validate();
        if (!valid) {
            return fail("GeometryTable::validate: " + valid.unwrap_err());
        }
        if (geometry_.size() != geometries_.size()) {
            return fail("geometry row count differs from the model");
        }
        for (const ModelGeometry &model : geometries_) {
            const auto row = geometry_.find(model.handle);
            if (!row || row.unwrap().get().revision != model.revision ||
                row.unwrap().get().value.sections.size() != model.sections ||
                row.unwrap().get().value.usage != model.usage || row.unwrap().get().value.writes != model.writes) {
                return fail("geometry row differs from the model");
            }
        }
        return Ok(unit);
    }

    static bool contains(const geometry::AxisAlignedBound3d &bounds, const Eigen::Vector3d &point) {
        const Eigen::Vector3d offset = (point - bounds.center()).cwiseAbs();
        const Eigen::Vector3d slack = bounds.halfExtent() * (1.0 + 1e-5) + Eigen::Vector3d::Constant(1e-3);
        return (offset.array() <= slack.array()).all();
    }

    static Eigen::Matrix3d linear(const ProxyTransform &transform) {
        return transform.rotation.toRotationMatrix().cast<f64>() * transform.scale.cast<f64>().asDiagonal();
    }

    static bool tight(const geometry::AxisAlignedBound3d &bounds, const geometry::AxisAlignedBound3f &local,
                      const ProxyTransform &transform, const std::vector<ProxyTransform> &instances) {
        const std::vector<ProxyTransform> once{ProxyTransform{}};
        Eigen::Vector3d max_offset = Eigen::Vector3d::Zero();
        for (const ProxyTransform &instance : instances.empty() ? once : instances) {
            for (const Eigen::Vector3f &corner : local.getCorners()) {
                const Eigen::Vector3d relative = instance.translation + linear(instance) * corner.cast<f64>();
                const Eigen::Vector3d point = transform.translation + linear(transform) * relative;
                if (!contains(bounds, point)) {
                    return false;
                }
                max_offset = max_offset.cwiseMax((point - bounds.center()).cwiseAbs());
            }
        }
        const Eigen::Vector3d slack = bounds.halfExtent() * 1e-4 + Eigen::Vector3d::Constant(1e-3);
        return ((bounds.halfExtent() - max_offset).array() <= slack.array()).all();
    }

    Result<Unit, std::string> check() {
        auto valid = scene_.validate();
        if (!valid) {
            return fail("validate: " + valid.unwrap_err());
        }
        auto geometry = checkGeometry();
        if (!geometry) {
            return geometry;
        }
        if (scene_.size() != model_.size()) {
            return fail("proxy count differs from the model");
        }
        std::unordered_set<u32> held_picks;
        for (ModelProxy &expected : model_) {
            const auto found = scene_.find(expected.handle);
            if (!found) {
                return fail("a live handle is not found");
            }
            const RenderProxy &proxy = found.unwrap().get();
            if (proxy.handle != expected.handle || proxy.geometry != expected.geometry ||
                proxy.local_bounds != expected.local_bounds || proxy.transform != expected.transform ||
                proxy.previous_transform != expected.previous || proxy.flags != expected.flags ||
                proxy.layer_mask != expected.layer_mask || proxy.sections.count != expected.sections.size() ||
                proxy.kind_data != expected.kind_data || proxy.previous_kind_data != expected.previous_kind_data) {
                return fail("proxy state differs from the model");
            }
            for (u32 section = 0; section < expected.sections.size(); ++section) {
                const auto material = scene_.sectionMaterial(expected.handle, section);
                if (!material || *material != expected.sections[section]) {
                    return fail("section material differs from the model");
                }
            }
            if (scene_.sectionMaterial(expected.handle, proxy.sections.count)) {
                return fail("section lookup past the end succeeded");
            }
            if (!tight(proxy.world_bounds, proxy.local_bounds, proxy.transform, proxy.instances)) {
                return fail("world bounds do not tightly enclose the transformed local bounds");
            }
            if (proxy.instances != expected.instances || proxy.pick_ids != expected.pick_ids) {
                return fail("instances or pick ids differ from the model");
            }
            for (u32 instance = 0; instance < expected.pick_ids.size(); ++instance) {
                const auto picked = scene_.resolvePick(expected.pick_ids[instance]);
                if (!picked || picked->first != expected.handle || picked->second != instance) {
                    return fail("a pick id does not resolve to its instance");
                }
            }
            held_picks.insert(expected.pick_ids.begin(), expected.pick_ids.end());
            // Section compaction moves spans; a moved span must be re-published.
            if (proxy.sections.first != expected.section_first) {
                expected.section_first = proxy.sections.first;
                mark(expected, ProxyDirty::Materials);
            }
        }
        const u32 pick_end = held_picks.empty() ? 0 : *std::max_element(held_picks.begin(), held_picks.end()) + 1;
        for (u32 id = 0; id < pick_end + 8; ++id) {
            if (scene_.resolvePick(id).has_value() != (held_picks.count(id) != 0)) {
                return fail("a pick id must resolve exactly when a live instance holds it");
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> consumeAndCheck() {
        for (ModelProxy &proxy : model_) {
            if (!proxy.moved && proxy.needs_settle) {
                proxy.previous = proxy.transform;
                mark(proxy, ProxyDirty::Transform);
            }
            if (!proxy.reposed && proxy.needs_pose_settle) {
                proxy.previous_kind_data = proxy.kind_data;
                mark(proxy, ProxyDirty::KindData);
            }
        }
        RenderSceneDelta delta = scene_.consumeDelta();

        std::sort(delta.removed_slots.begin(), delta.removed_slots.end());
        std::sort(expected_removed_.begin(), expected_removed_.end());
        if (delta.removed_slots != expected_removed_) {
            return fail("removed slots differ from the model");
        }
        expected_removed_.clear();

        std::unordered_map<u64, ProxyDirty> updates;
        for (const ProxyUpdate &update : delta.updated) {
            const u64 key = (static_cast<u64>(update.handle.index) << 32U) | update.handle.generation;
            if (update.dirty == ProxyDirty::None || !updates.emplace(key, update.dirty).second) {
                return fail("delta reports an empty or duplicated update");
            }
        }
        usize expected_updates = 0;
        for (ModelProxy &proxy : model_) {
            if (proxy.dirty == ProxyDirty::None) {
                continue;
            }
            ++expected_updates;
            const u64 key = (static_cast<u64>(proxy.handle.index) << 32U) | proxy.handle.generation;
            const auto update = updates.find(key);
            if (update == updates.end() || update->second != proxy.dirty) {
                return fail("delta dirty bits differ from the model");
            }
            proxy.needs_settle = hasDirty(proxy.dirty, ProxyDirty::Transform) && proxy.previous != proxy.transform;
            proxy.needs_pose_settle =
                hasDirty(proxy.dirty, ProxyDirty::KindData) && proxy.previous_kind_data != proxy.kind_data;
            proxy.dirty = ProxyDirty::None;
            proxy.moved = false;
            proxy.reposed = false;
        }
        if (expected_updates != updates.size()) {
            return fail("delta reports updates the model does not expect");
        }
        return check();
    }

    RenderScene scene_;
    std::vector<ModelProxy> model_;
    std::vector<RenderProxyHandle> stale_;
    std::vector<u32> expected_removed_;
    GeometryTable geometry_;
    std::vector<ModelGeometry> geometries_;
    std::vector<GeometryHandle> stale_geometries_;
};

} // namespace vernon::render::testing

#endif
