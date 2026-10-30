#include "render/frame/mesh_geometry_passes.h"

#include "render/frame/builtin_geometry_passes.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/texture_binding.h"

#include <utility>

namespace vernon::render {
namespace {

namespace attributes = geometry::attributes;

// The static mesh the SkinnedMesh binding group nests.
constexpr const char *skinned_mesh_group = "geometry.mesh.";

/// The triangle indices a mesh kind derived for `geometry`.
const std::vector<u32> &meshIndices(const Geometry &geometry) {
    return geometry.payloadAs<MeshPayload>().expect("a mesh kind derives a MeshPayload").get().indices;
}

/// One row per corner of `point_values`, the value of the corner's point.
template <typename T>
std::vector<T> gather(const std::vector<T> &point_values, const std::vector<geometry::PointIndex> &corner_points) {
    std::vector<T> corners;
    corners.reserve(corner_points.size());
    for (const geometry::PointIndex point : corner_points) {
        corners.push_back(point_values[point.value]);
    }
    return corners;
}

/// Uploads the ranges of `attribute` written since `revision`, or all of it when those are unknown; counts the bytes.
template <typename T>
Result<Unit, std::string> writeChanged(DeviceBuffer &buffer, const geometry::MeshAttributes &store,
                                       const geometry::Attribute<T> &attribute, u64 revision, u64 &bytes) {
    const std::vector<T> &values = store.get(attribute).unwrap().get();
    const Option<std::vector<geometry::ChangedRange>> changed = store.changedSince(attribute.name, revision);
    if (!changed) {
        bytes += values.size() * sizeof(T);
        return buffer.write(values);
    }
    for (const geometry::ChangedRange &range : changed.unwrap()) {
        const usize size = (range.last - range.first) * sizeof(T);
        auto written = buffer.write(range.first * sizeof(T), values.data() + range.first, size);
        if (!written) {
            return written;
        }
        bytes += size;
    }
    return Ok(unit);
}

std::array<u64, 5> revisionsOf(const geometry::MeshAttributes &store) {
    return {store.revision(attributes::position.name), store.revision(attributes::normal.name),
            store.revision(attributes::tangent.name), store.revision(attributes::uv0.name),
            store.revision(attributes::color0.name)};
}

/// The mesh's color0, or white corners for a mesh without it.
std::vector<Eigen::Vector4f> cornerColors(const geometry::SurfaceMesh &mesh) {
    if (auto colors = mesh.attributes().get(attributes::color0)) {
        return colors.unwrap().get();
    }
    return std::vector<Eigen::Vector4f>(mesh.cornerCount(), Eigen::Vector4f::Ones());
}

Result<MeshBuffers, std::string>
fromRows(const std::vector<Eigen::Vector3f> &positions, const std::vector<Eigen::Vector3f> &normals,
         const std::vector<Eigen::Vector4f> &tangents, const std::vector<Eigen::Vector2f> &uvs,
         const std::vector<Eigen::Vector4f> &colors, const std::vector<u32> &triangle_indices) {
    MeshBuffers buffers;
    buffers.corners = positions.size();
    buffers.uploaded_indices = triangle_indices;
    auto position = upload(positions, vertex_buffer_usage);
    auto normal = upload(normals, vertex_buffer_usage);
    auto tangent = upload(tangents, vertex_buffer_usage);
    auto uv0 = upload(uvs, vertex_buffer_usage);
    auto color0 = upload(colors, vertex_buffer_usage);
    auto indices = upload(triangle_indices, VERNON_RHI_BUFFER_INDEX);
    for (auto *created : {&position, &normal, &tangent, &uv0, &color0, &indices}) {
        if (!*created) {
            return Err(std::move(*created).unwrap_err());
        }
    }
    buffers.position = std::move(position).unwrap();
    buffers.normal = std::move(normal).unwrap();
    buffers.tangent = std::move(tangent).unwrap();
    buffers.uv0 = std::move(uv0).unwrap();
    buffers.color0 = std::move(color0).unwrap();
    buffers.indices = std::move(indices).unwrap();
    return Ok(std::move(buffers));
}

class StaticMeshMirror final : public GeometryRowMirror {
public:
    StaticMeshMirror(MeshBuffers buffers, SealedSet set) : buffers_(std::move(buffers)), set_(std::move(set)) {}

    program::ProgramIndexedDraw draw(const GeometrySection &section) const override { return buffers_.draw(section); }

    Result<const SealedSet *, std::string> geometrySet(const RenderProxy &proxy, GeometryPassContext &) override {
        return sharedGeometrySet(proxy, set_);
    }

    Result<u64, std::string> write(const Geometry &geometry) override { return buffers_.update(geometry); }

    Result<Unit, std::string> validate(LiveSets &geometry_sets) const override {
        if (!buffers_.valid() || set_ == nullptr) {
            return Err(std::string("static mesh mirror has no buffers or geometry set"));
        }
        geometry_sets.insert(set_.get());
        return Ok(unit);
    }

private:
    MeshBuffers buffers_;
    SealedSet set_;
};

class StaticMeshState final : public GeometryKindState {
public:
    Result<std::unique_ptr<GeometryRowMirror>, std::string> mirror(const Geometry &geometry,
                                                                   GeometryPassContext &context) override {
        auto pipeline = context.depthPipeline(geometry.kind);
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        auto buffers = MeshBuffers::create(geometry);
        if (!buffers) {
            return Err(std::move(buffers).unwrap_err());
        }
        program::ProgramBindingSet set(pipeline.unwrap()->program);
        auto bound = buffers.unwrap().bind(set, "", mesh_geometry_group);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        auto sealed = sealSet(set, *pipeline.unwrap());
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        return Ok<std::unique_ptr<GeometryRowMirror>>(
            std::make_unique<StaticMeshMirror>(std::move(buffers).unwrap(), std::move(sealed).unwrap()));
    }
};

/// A skinned row's mesh and the joint influences of its points, gathered to its corners like the positions.
struct SkinnedBuffers {
    MeshBuffers mesh;
    std::shared_ptr<DeviceBuffer> joints;
    std::shared_ptr<DeviceBuffer> weights;
    /// The joints a pose must provide.
    u32 joint_count{};

    static Result<SkinnedBuffers, std::string> create(const Geometry &geometry) {
        auto mesh = MeshBuffers::create(geometry);
        if (!mesh) {
            return Err(std::move(mesh).unwrap_err());
        }
        const geometry::SurfaceMesh &surface = *geometryMesh(geometry);
        const geometry::MeshAttributes &store = surface.attributes();
        auto joints = upload(gather(store.get(attributes::joint_indices).unwrap().get(), surface.cornerPoints()),
                             vertex_buffer_usage);
        if (!joints) {
            return Err(std::move(joints).unwrap_err());
        }
        auto weights = upload(gather(store.get(attributes::joint_weights).unwrap().get(), surface.cornerPoints()),
                              vertex_buffer_usage);
        if (!weights) {
            return Err(std::move(weights).unwrap_err());
        }
        const u32 joint_count =
            geometry.payloadAs<MeshPayload>().expect("a mesh kind derives a MeshPayload").get().jointCount();
        return Ok(SkinnedBuffers{std::move(mesh).unwrap(), std::move(joints).unwrap(), std::move(weights).unwrap(),
                                 joint_count});
    }
};

/// geometry.py's `SkinnedMesh.bones`: texel (row, joint) is that row of the joint's row-major matrix.
Result<Texture2D, std::string> boneTexture(const SkinPose &pose) {
    Texture2DDescriptor descriptor;
    descriptor.size = {4, pose.jointCount()};
    descriptor.format = TextureFormat::RGBA32Float;
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data_type = TextureDataType::Float32;
    upload.data = pose.bones.data();
    Texture2D bones;
    auto created = bones.createTexture(defaultResidentStorage(), descriptor, {&upload, 1});
    if (!created) {
        return Err("bones of " + std::to_string(pose.jointCount()) + " joints: " + created.unwrap_err());
    }
    return Ok(std::move(bones));
}

Result<Unit, std::string> writeBones(Texture2D &bones, const SkinPose &pose) {
    Texture2DUploadDescriptor upload;
    upload.size = {4, pose.jointCount()};
    upload.data_type = TextureDataType::Float32;
    upload.data = pose.bones.data();
    auto uploaded = bones.uploadTexture(TextureUploadBatch<Texture2DUploadDescriptor>{&upload, 1});
    if (!uploaded) {
        return Err("bones of " + std::to_string(pose.jointCount()) + " joints: " + uploaded.unwrap_err());
    }
    return Ok(unit);
}

/// The bones and geometry set of one skinned proxy, current while its pose and its row's buffers are the ones held
/// here. Holding both keeps their addresses from being reused while they are compared.
struct PoseMirror {
    std::shared_ptr<const GeometryKindData> kind_data;
    std::shared_ptr<const SkinnedBuffers> buffers;
    Texture2D bones;
    SealedSet set;
};

class SkinnedMeshState final : public GeometryKindState {
public:
    Result<std::unique_ptr<GeometryRowMirror>, std::string> mirror(const Geometry &geometry,
                                                                   GeometryPassContext &context) override;

    void removeProxy(u32 slot) override {
        if (slot < poses_.size()) {
            poses_[slot].reset();
        }
    }

    Result<Unit, std::string> validate(LiveSets &geometry_sets) const override {
        for (const Option<PoseMirror> &entry : poses_) {
            if (!entry) {
                continue;
            }
            if (entry->kind_data == nullptr || entry->buffers == nullptr || !entry->bones.valid() ||
                entry->set == nullptr) {
                return Err(std::string("pose mirror row has no pose, buffers, bones or geometry set"));
            }
            geometry_sets.insert(entry->set.get());
        }
        return Ok(unit);
    }

    /// The geometry set `proxy` draws `buffers` with, mirroring its pose first if it changed.
    Result<const SealedSet *, std::string> poseSet(const RenderProxy &proxy,
                                                   const std::shared_ptr<const SkinnedBuffers> &buffers,
                                                   GeometryPassContext &context) {
        if (poses_.size() <= proxy.handle.index) {
            poses_.resize(proxy.handle.index + 1);
        }
        Option<PoseMirror> &entry = poses_[proxy.handle.index];
        if (entry && entry->buffers == buffers && entry->kind_data != proxy.kind_data) {
            // A pose of as many joints writes into the bones the set binds, so the set, and the batches and recordings
            // naming it, survive an animation. The upload is in queue order: frames in flight still read the old pose.
            const auto *pose = dynamic_cast<const SkinPose *>(proxy.kind_data.get());
            if (pose != nullptr && pose->jointCount() == entry->bones.descriptor().size[1]) {
                auto written = writeBones(entry->bones, *pose);
                if (!written) {
                    return Err(std::move(written).unwrap_err());
                }
                entry->kind_data = proxy.kind_data;
                context.countKindDataUpload();
            }
        }
        if (!entry || entry->kind_data != proxy.kind_data || entry->buffers != buffers) {
            auto mirrored = mirrorPose(proxy, buffers, context);
            if (!mirrored) {
                return Err(std::move(mirrored).unwrap_err());
            }
            entry = std::move(mirrored).unwrap();
        }
        return Ok<const SealedSet *>(&entry->set);
    }

private:
    /// New bones and a new set, for a proxy's first pose or one of another joint count: the sets retain the old bones
    /// until the frames that read them retire.
    static Result<PoseMirror, std::string> mirrorPose(const RenderProxy &proxy,
                                                      const std::shared_ptr<const SkinnedBuffers> &buffers,
                                                      GeometryPassContext &context) {
        const auto *pose = dynamic_cast<const SkinPose *>(proxy.kind_data.get());
        if (pose == nullptr || pose->jointCount() < buffers->joint_count) {
            return Err("skinned render proxy needs a pose of at least " + std::to_string(buffers->joint_count) +
                       " joints");
        }
        auto pipeline = context.depthPipeline(skinnedMeshKind());
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        auto bones = boneTexture(*pose);
        if (!bones) {
            return Err(std::move(bones).unwrap_err());
        }
        PoseMirror mirror{proxy.kind_data, buffers, std::move(bones).unwrap(), nullptr};
        auto image = programImageBinding(mirror.bones);
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        const u64 corners = buffers->mesh.corners;
        program::ProgramBindingSet set(pipeline.unwrap()->program);
        auto bound = buffers->mesh.bind(set, "", skinned_mesh_group);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        for (auto skin_bound : {set.bind("geometry.joints", table(buffers->joints, VERNON_DATA_I32, {corners, 4})),
                                set.bind("geometry.weights", table(buffers->weights, VERNON_DATA_F32, {corners, 4})),
                                set.bind("geometry.bones", image.unwrap())}) {
            if (!skin_bound) {
                return Err(std::move(skin_bound).unwrap_err());
            }
        }
        auto sealed = sealSet(set, *pipeline.unwrap());
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        mirror.set = std::move(sealed).unwrap();
        context.countKindDataUpload();
        return Ok(std::move(mirror));
    }

    // By proxy slot.
    std::vector<Option<PoseMirror>> poses_;
};

/// A skinned row draws with a set per proxy, which binds the proxy's pose, so its geometry sets live in the state.
class SkinnedMeshMirror final : public GeometryRowMirror {
public:
    SkinnedMeshMirror(SkinnedMeshState &state, std::shared_ptr<const SkinnedBuffers> buffers)
        : state_(state), buffers_(std::move(buffers)) {}

    program::ProgramIndexedDraw draw(const GeometrySection &section) const override {
        return buffers_->mesh.draw(section);
    }

    Result<const SealedSet *, std::string> geometrySet(const RenderProxy &proxy,
                                                       GeometryPassContext &context) override {
        return state_.poseSet(proxy, buffers_, context);
    }

    Result<Unit, std::string> validate(LiveSets &) const override {
        if (buffers_ == nullptr || !buffers_->mesh.valid() || buffers_->joints == nullptr ||
            buffers_->weights == nullptr) {
            return Err(std::string("skinned mesh mirror has no mesh or joint buffers"));
        }
        return Ok(unit);
    }

private:
    SkinnedMeshState &state_;
    std::shared_ptr<const SkinnedBuffers> buffers_;
};

Result<std::unique_ptr<GeometryRowMirror>, std::string> SkinnedMeshState::mirror(const Geometry &geometry,
                                                                                 GeometryPassContext &) {
    auto buffers = SkinnedBuffers::create(geometry);
    if (!buffers) {
        return Err(std::move(buffers).unwrap_err());
    }
    return Ok<std::unique_ptr<GeometryRowMirror>>(std::make_unique<SkinnedMeshMirror>(
        *this, std::make_shared<const SkinnedBuffers>(std::move(buffers).unwrap())));
}

template <typename State> class MeshPasses final : public GeometryKindPasses {
public:
    explicit MeshPasses(GeometryKindId kind) : GeometryKindPasses(kind->name(), false) {}

    std::unique_ptr<GeometryKindState> makeState() const override { return std::make_unique<State>(); }
};

} // namespace

Result<MeshBuffers, std::string> MeshBuffers::create(const Geometry &geometry) {
    const geometry::SurfaceMesh &mesh = *geometryMesh(geometry);
    const geometry::MeshAttributes &store = mesh.attributes();
    auto buffers = fromRows(gather(mesh.positions(), mesh.cornerPoints()), store.get(attributes::normal).unwrap().get(),
                            store.get(attributes::tangent).unwrap().get(), store.get(attributes::uv0).unwrap().get(),
                            cornerColors(mesh), meshIndices(geometry));
    if (buffers) {
        buffers.unwrap().revisions = revisionsOf(store);
    }
    return buffers;
}

Result<MeshBuffers, std::string> MeshBuffers::placeholder() {
    return fromRows({Eigen::Vector3f::Zero()}, {Eigen::Vector3f::UnitZ()}, {Eigen::Vector4f(1.0F, 0.0F, 0.0F, 1.0F)},
                    {Eigen::Vector2f::Zero()}, {Eigen::Vector4f::Ones()}, {0});
}

Result<u64, std::string> MeshBuffers::update(const Geometry &geometry) {
    const geometry::SurfaceMesh &mesh = *geometryMesh(geometry);
    const geometry::MeshAttributes &store = mesh.attributes();
    u64 bytes = 0;
    if (store.revision(attributes::position.name) != revisions[0]) {
        const std::vector<Eigen::Vector3f> gathered = gather(mesh.positions(), mesh.cornerPoints());
        auto written = position->write(gathered);
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
        bytes += gathered.size() * sizeof(Eigen::Vector3f);
    }
    for (auto written : {writeChanged(*normal, store, attributes::normal, revisions[1], bytes),
                         writeChanged(*tangent, store, attributes::tangent, revisions[2], bytes),
                         writeChanged(*uv0, store, attributes::uv0, revisions[3], bytes)}) {
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    // A color0 the mesh gained is written whole, as no range log reaches revision 0; one it lost turns white.
    if (store.revision(attributes::color0.name) != revisions[4]) {
        Result<Unit, std::string> written = Ok(unit);
        if (store.has(attributes::color0.name)) {
            written = writeChanged(*color0, store, attributes::color0, revisions[4], bytes);
        } else {
            const std::vector<Eigen::Vector4f> white = cornerColors(mesh);
            bytes += white.size() * sizeof(Eigen::Vector4f);
            written = color0->write(white);
        }
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    const std::vector<u32> &written_indices = meshIndices(geometry);
    if (written_indices != uploaded_indices) {
        auto written = indices->write(written_indices);
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
        bytes += written_indices.size() * sizeof(u32);
        uploaded_indices = written_indices;
    }
    revisions = revisionsOf(store);
    return Ok(bytes);
}

Result<Unit, std::string> MeshBuffers::bind(program::ProgramBindingSet &bindings, const std::string &prefix,
                                            const std::string &group) const {
    const std::string bound_group = prefix + group;
    for (auto bound : {bindings.bind(bound_group + "position", table(position, VERNON_DATA_F32, {corners, 3})),
                       bindings.bind(bound_group + "normal", table(normal, VERNON_DATA_F32, {corners, 3})),
                       bindings.bind(bound_group + "tangent", table(tangent, VERNON_DATA_F32, {corners, 4})),
                       bindings.bind(bound_group + "uv0", table(uv0, VERNON_DATA_F32, {corners, 2})),
                       bindings.bind(bound_group + "color0", table(color0, VERNON_DATA_F32, {corners, 4}))}) {
        if (!bound) {
            return bound;
        }
    }
    return Ok(unit);
}

namespace detail {

std::unique_ptr<const GeometryKindPasses> makeStaticMeshPasses() {
    return std::make_unique<MeshPasses<StaticMeshState>>(staticMeshKind());
}

std::unique_ptr<const GeometryKindPasses> makeSkinnedMeshPasses() {
    return std::make_unique<MeshPasses<SkinnedMeshState>>(skinnedMeshKind());
}

} // namespace detail

} // namespace vernon::render
