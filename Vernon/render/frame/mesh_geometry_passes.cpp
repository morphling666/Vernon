#include "render/frame/mesh_geometry_passes.h"

#include "render/frame/builtin_geometry_passes.h"
#include "render/scene/mesh_geometry.h"
#include "render/texture/texture_binding.h"

#include <algorithm>
#include <iterator>
#include <map>
#include <string>
#include <utility>

namespace vernon::render {
namespace {

namespace attributes = geometry::attributes;

// The static mesh the SkinnedMesh and DeformedMesh binding groups nest.
constexpr const char *nested_mesh_group = "geometry.mesh.";
// geometry.py's PARTICLE_ROW and EMBEDDING_ROW: a DeformedMesh's particles and embedded points per texture row.
constexpr u32 particle_row = 1024;
constexpr u32 embedding_row = 256;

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

/// Writes `values` over rows [first_row, first_row + rows) of `buffer`, which they must fill; counts the bytes.
template <typename T>
Result<Unit, std::string> writeWhole(backend::DeviceBuffer &buffer, u64 first_row, u64 rows,
                                     const std::vector<T> &values, u64 &bytes) {
    if (values.size() != rows) {
        return Err("a mesh written in place keeps its " + std::to_string(rows) + " rows, not " +
                   std::to_string(values.size()));
    }
    bytes += values.size() * sizeof(T);
    return buffer.write(first_row * sizeof(T), values.data(), values.size() * sizeof(T));
}

/// Uploads the ranges of `attribute` written since `revision` into the mesh's rows from `first_row`, or all of it when
/// there is no revision or the ranges are unknown; counts the bytes.
template <typename T>
Result<Unit, std::string> writeChanged(backend::DeviceBuffer &buffer, u64 first_row, u64 rows,
                                       const geometry::MeshAttributes &store, const geometry::Attribute<T> &attribute,
                                       Option<u64> revision, u64 &bytes) {
    const std::vector<T> &values = store.get(attribute).unwrap().get();
    const Option<std::vector<geometry::ChangedRange>> changed =
        revision ? store.changedSince(attribute.name, *revision) : none;
    if (!changed) {
        return writeWhole(buffer, first_row, rows, values, bytes);
    }
    for (const geometry::ChangedRange &range : changed.unwrap()) {
        if (range.last > rows) {
            return Err("a mesh written in place keeps its " + std::to_string(rows) + " rows");
        }
        const usize size = (range.last - range.first) * sizeof(T);
        auto written = buffer.write((first_row + range.first) * sizeof(T), values.data() + range.first, size);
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
    auto position = backend::upload(positions, vertex_buffer_usage);
    auto normal = backend::upload(normals, vertex_buffer_usage);
    auto tangent = backend::upload(tangents, vertex_buffer_usage);
    auto uv0 = backend::upload(uvs, vertex_buffer_usage);
    auto color0 = backend::upload(colors, vertex_buffer_usage);
    auto indices = backend::upload(triangle_indices, VERNON_HAL_BUFFER_INDEX);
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

/// The rows one mesh holds in columns laid out like MeshBuffers': `corners` corners from `first_corner` and `indices`
/// indices from `first_index`. The indices are the mesh's own, which draws offset by `first_corner` as base vertex.
struct MeshRows {
    u64 first_corner{};
    u64 corners{};
    u64 first_index{};
    u64 indices{};
    /// What the rows hold: the revisions of position, normal, tangent, uv0 and color0 (0 while the mesh has no
    /// color0), and the indices.
    std::array<u64, 5> revisions{};
    std::vector<u32> uploaded_indices;
};

/// Uploads `geometry` into `rows` of `columns`: all of it when `whole`, else what changed since the rows were
/// written. A mesh keeps its corner and index counts. Returns the bytes uploaded.
Result<u64, std::string> writeRows(const MeshBuffers &columns, MeshRows &rows, const Geometry &geometry, bool whole) {
    const geometry::SurfaceMesh &mesh = *geometryMesh(geometry);
    const geometry::MeshAttributes &store = mesh.attributes();
    u64 bytes = 0;
    if (whole || store.revision(attributes::position.name) != rows.revisions[0]) {
        auto written = writeWhole(*columns.position, rows.first_corner, rows.corners,
                                  gather(mesh.positions(), mesh.cornerPoints()), bytes);
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    const auto since = [&](usize column) { return whole ? Option<u64>(none) : Option<u64>(rows.revisions[column]); };
    for (auto written :
         {writeChanged(*columns.normal, rows.first_corner, rows.corners, store, attributes::normal, since(1), bytes),
          writeChanged(*columns.tangent, rows.first_corner, rows.corners, store, attributes::tangent, since(2), bytes),
          writeChanged(*columns.uv0, rows.first_corner, rows.corners, store, attributes::uv0, since(3), bytes)}) {
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    // A color0 the mesh gained is written whole, as no range log reaches revision 0; one it lost turns white.
    if (whole || store.revision(attributes::color0.name) != rows.revisions[4]) {
        Result<Unit, std::string> written = Ok(unit);
        if (store.has(attributes::color0.name)) {
            written = writeChanged(*columns.color0, rows.first_corner, rows.corners, store, attributes::color0,
                                   since(4), bytes);
        } else {
            written = writeWhole(*columns.color0, rows.first_corner, rows.corners, cornerColors(mesh), bytes);
        }
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    const std::vector<u32> &written_indices = meshIndices(geometry);
    if (whole || written_indices != rows.uploaded_indices) {
        auto written = writeWhole(*columns.indices, rows.first_index, rows.indices, written_indices, bytes);
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
        rows.uploaded_indices = written_indices;
    }
    rows.revisions = revisionsOf(store);
    return Ok(bytes);
}

/// First-fit ranges of a column, coalesced when released. Empty ranges take no room.
class RangeAllocator {
public:
    explicit RangeAllocator(u64 capacity) : capacity_(capacity) {
        if (capacity_ != 0) {
            free_.emplace(0, capacity_);
        }
    }

    Option<u64> allocate(u64 size) {
        if (size == 0) {
            return Option<u64>(0);
        }
        for (auto range = free_.begin(); range != free_.end(); ++range) {
            if (range->second < size) {
                continue;
            }
            const u64 offset = range->first;
            const u64 left = range->second - size;
            free_.erase(range);
            if (left != 0) {
                free_.emplace(offset + size, left);
            }
            used_ += size;
            return Option<u64>(offset);
        }
        return none;
    }

    void release(u64 offset, u64 size) {
        if (size == 0) {
            return;
        }
        used_ -= size;
        u64 begin = offset;
        u64 end = offset + size;
        auto next = free_.lower_bound(offset);
        if (next != free_.begin()) {
            auto previous = std::prev(next);
            if (previous->first + previous->second == begin) {
                begin = previous->first;
                free_.erase(previous);
            }
        }
        if (next != free_.end() && next->first == end) {
            end += next->second;
            free_.erase(next);
        }
        free_.emplace(begin, end - begin);
    }

    bool empty() const { return used_ == 0; }

    /// The free ranges lie inside the column, apart from each other, and leave exactly the used rows.
    Result<Unit, std::string> validate() const {
        u64 free_rows = 0;
        u64 last_end = 0;
        bool first = true;
        for (const auto &[offset, size] : free_) {
            if (size == 0 || offset + size > capacity_ || (!first && offset <= last_end)) {
                return Err(std::string("mesh chunk free ranges overlap, touch or leave the column"));
            }
            free_rows += size;
            last_end = offset + size;
            first = false;
        }
        if (free_rows + used_ != capacity_) {
            return Err(std::string("mesh chunk free and used rows do not fill the column"));
        }
        return Ok(unit);
    }

private:
    u64 capacity_;
    u64 used_{};
    // By offset: the size of each free range.
    std::map<u64, u64> free_;
};

/// Columns static meshes share, so the draws of one material set over the chunk's meshes bind one geometry set and
/// the pass table merges them into one draw stream. A chunk never grows: its set stays the one batches and
/// recordings name, and a mesh that fits in no chunk opens another.
struct MeshChunk {
    MeshBuffers columns;
    SealedSet set;
    RangeAllocator corners;
    RangeAllocator indices;
};

class StaticMeshState;

class StaticMeshMirror final : public GeometryRowMirror {
public:
    StaticMeshMirror(StaticMeshState &state, std::shared_ptr<MeshChunk> chunk, MeshRows rows)
        : state_(state), chunk_(std::move(chunk)), rows_(std::move(rows)) {}
    ~StaticMeshMirror() override;
    StaticMeshMirror(const StaticMeshMirror &) = delete;
    StaticMeshMirror &operator=(const StaticMeshMirror &) = delete;

    program::ProgramIndexedDraw draw(const GeometrySection &section) const override {
        GeometrySection placed = section;
        placed.first_index += static_cast<u32>(rows_.first_index);
        program::ProgramIndexedDraw draw = indexedDraw(chunk_->columns.indices, placed);
        draw.base_vertex = static_cast<i32>(rows_.first_corner);
        return draw;
    }

    Result<const SealedSet *, std::string> geometrySet(const RenderProxy &proxy, GeometryPassContext &) override {
        return sharedGeometrySet(proxy, chunk_->set);
    }

    Result<u64, std::string> write(const Geometry &geometry) override {
        return writeRows(chunk_->columns, rows_, geometry, false);
    }

    /// Writes all of `geometry`, the row's first contents.
    Result<u64, std::string> upload(const Geometry &geometry) {
        return writeRows(chunk_->columns, rows_, geometry, true);
    }

    Result<Unit, std::string> validate(LiveSets &geometry_sets) const override {
        if (chunk_ == nullptr || !chunk_->columns.valid() || chunk_->set == nullptr ||
            rows_.first_corner + rows_.corners > chunk_->columns.corners ||
            rows_.first_index + rows_.indices > chunk_->columns.indices->byteSize() / sizeof(u32)) {
            return Err(std::string("static mesh mirror lies outside its chunk"));
        }
        geometry_sets.insert(chunk_->set.get());
        return Ok(unit);
    }

private:
    StaticMeshState &state_;
    std::shared_ptr<MeshChunk> chunk_;
    MeshRows rows_;
};

class StaticMeshState final : public GeometryKindState {
public:
    Result<std::unique_ptr<GeometryRowMirror>, std::string> mirror(const Geometry &geometry,
                                                                   GeometryPassContext &context) override {
        const u64 corners = geometryMesh(geometry)->cornerPoints().size();
        const u64 indices = meshIndices(geometry).size();
        auto placed = place(corners, indices, context);
        if (!placed) {
            return Err(std::move(placed).unwrap_err());
        }
        auto [chunk, rows] = std::move(placed).unwrap();
        // The mirror releases its rows if the upload fails.
        auto mirrored = std::make_unique<StaticMeshMirror>(*this, std::move(chunk), std::move(rows));
        auto written = mirrored->upload(geometry);
        if (!written) {
            return Err(std::move(written).unwrap_err());
        }
        return Ok<std::unique_ptr<GeometryRowMirror>>(std::move(mirrored));
    }

    void release(const std::shared_ptr<MeshChunk> &chunk, const MeshRows &rows) {
        chunk->corners.release(rows.first_corner, rows.corners);
        chunk->indices.release(rows.first_index, rows.indices);
        // An empty chunk other than the last goes with its last mirror; the sets of recordings keep its buffers.
        if (chunk->corners.empty() && chunk->indices.empty() && chunks_.size() > 1) {
            chunks_.erase(std::remove(chunks_.begin(), chunks_.end(), chunk), chunks_.end());
        }
    }

    Result<Unit, std::string> validate(LiveSets &geometry_sets) const override {
        for (const std::shared_ptr<MeshChunk> &chunk : chunks_) {
            if (chunk == nullptr || !chunk->columns.valid() || chunk->set == nullptr) {
                return Err(std::string("static mesh chunk has no columns or geometry set"));
            }
            for (auto valid : {chunk->corners.validate(), chunk->indices.validate()}) {
                if (!valid) {
                    return valid;
                }
            }
            geometry_sets.insert(chunk->set.get());
        }
        return Ok(unit);
    }

private:
    static constexpr u64 min_chunk_rows = u64{1} << 16U;
    static constexpr u64 max_chunk_rows = u64{1} << 20U;

    /// Rows for a mesh of `corners` corners and `indices` indices in the first chunk with room for both.
    Result<std::pair<std::shared_ptr<MeshChunk>, MeshRows>, std::string> place(u64 corners, u64 indices,
                                                                               GeometryPassContext &context) {
        for (const std::shared_ptr<MeshChunk> &chunk : chunks_) {
            const Option<u64> first_corner = chunk->corners.allocate(corners);
            if (!first_corner) {
                continue;
            }
            const Option<u64> first_index = chunk->indices.allocate(indices);
            if (!first_index) {
                chunk->corners.release(*first_corner, corners);
                continue;
            }
            MeshRows rows;
            rows.first_corner = *first_corner;
            rows.corners = corners;
            rows.first_index = *first_index;
            rows.indices = indices;
            return Ok(std::make_pair(chunk, std::move(rows)));
        }
        auto opened = openChunk(std::max({next_chunk_rows_, corners, indices}), context);
        if (!opened) {
            return Err(std::move(opened).unwrap_err());
        }
        next_chunk_rows_ = std::min(next_chunk_rows_ * 2, max_chunk_rows);
        chunks_.push_back(std::move(opened).unwrap());
        return place(corners, indices, context);
    }

    static Result<std::shared_ptr<MeshChunk>, std::string> openChunk(u64 rows, GeometryPassContext &context) {
        auto pipeline = context.depthPipeline(staticMeshKind());
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        MeshBuffers columns;
        columns.corners = rows;
        auto position = backend::DeviceBuffer::create(rows * sizeof(Eigen::Vector3f), vertex_buffer_usage);
        auto normal = backend::DeviceBuffer::create(rows * sizeof(Eigen::Vector3f), vertex_buffer_usage);
        auto tangent = backend::DeviceBuffer::create(rows * sizeof(Eigen::Vector4f), vertex_buffer_usage);
        auto uv0 = backend::DeviceBuffer::create(rows * sizeof(Eigen::Vector2f), vertex_buffer_usage);
        auto color0 = backend::DeviceBuffer::create(rows * sizeof(Eigen::Vector4f), vertex_buffer_usage);
        auto indices = backend::DeviceBuffer::create(rows * sizeof(u32), VERNON_HAL_BUFFER_INDEX);
        for (auto *created : {&position, &normal, &tangent, &uv0, &color0, &indices}) {
            if (!*created) {
                return Err(std::move(*created).unwrap_err());
            }
        }
        columns.position = std::move(position).unwrap();
        columns.normal = std::move(normal).unwrap();
        columns.tangent = std::move(tangent).unwrap();
        columns.uv0 = std::move(uv0).unwrap();
        columns.color0 = std::move(color0).unwrap();
        columns.indices = std::move(indices).unwrap();
        program::ProgramBindingSet set(pipeline.unwrap()->program);
        auto bound = columns.bind(set, "", mesh_geometry_group);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        auto sealed = sealSet(set, *pipeline.unwrap());
        if (!sealed) {
            return Err(std::move(sealed).unwrap_err());
        }
        return Ok(std::make_shared<MeshChunk>(
            MeshChunk{std::move(columns), std::move(sealed).unwrap(), RangeAllocator(rows), RangeAllocator(rows)}));
    }

    // The chunks with room for meshes, the last opened last.
    std::vector<std::shared_ptr<MeshChunk>> chunks_;
    u64 next_chunk_rows_{min_chunk_rows};
};

StaticMeshMirror::~StaticMeshMirror() { state_.release(chunk_, rows_); }

/// RGBA32F texels a vertex stage reads without filtering: `size` columns and rows, four floats per texel.
struct Texels {
    std::array<u32, 2> size{};
    std::vector<f32> data;
};

Result<Texture2D, std::string> texelTexture(const Texels &texels, const std::string &what) {
    Texture2DDescriptor descriptor;
    descriptor.size = texels.size;
    descriptor.format = TextureFormat::RGBA32Float;
    Texture2DUploadDescriptor upload;
    upload.size = descriptor.size;
    upload.data_type = TextureDataType::Float32;
    upload.data = texels.data.data();
    Texture2D texture;
    auto created = texture.createTexture(defaultResidentStorage(), descriptor, {&upload, 1});
    if (!created) {
        return Err(what + ": " + created.unwrap_err());
    }
    return Ok(std::move(texture));
}

Result<Unit, std::string> writeTexels(Texture2D &texture, const Texels &texels, const std::string &what) {
    Texture2DUploadDescriptor upload;
    upload.size = texels.size;
    upload.data_type = TextureDataType::Float32;
    upload.data = texels.data.data();
    auto uploaded = texture.uploadTexture(TextureUploadBatch<Texture2DUploadDescriptor>{&upload, 1});
    if (!uploaded) {
        return Err(what + ": " + uploaded.unwrap_err());
    }
    return Ok(unit);
}

/// `texels`, `per_item` consecutive ones per item, packed `items_per_row` items to a texture row; the last row's tail
/// is zero.
Texels packedTexels(const std::vector<Eigen::Vector4f> &texels, u32 per_item, u32 items_per_row) {
    const auto items = static_cast<u32>(texels.size() / per_item);
    const u32 columns = std::min(items, items_per_row);
    const u32 rows = (items + items_per_row - 1) / items_per_row;
    Texels packed{{columns * per_item, rows},
                  std::vector<f32>(static_cast<usize>(columns) * per_item * rows * 4, 0.0F)};
    for (usize texel = 0; texel < texels.size(); ++texel) {
        std::copy_n(texels[texel].data(), 4, packed.data.begin() + static_cast<std::ptrdiff_t>(texel * 4));
    }
    return packed;
}

/// A skinned row's mesh and the joint influences of its points, gathered to its corners like the positions.
struct SkinnedBuffers {
    MeshBuffers mesh;
    std::shared_ptr<backend::DeviceBuffer> joints;
    std::shared_ptr<backend::DeviceBuffer> weights;
    /// The joints a pose must provide.
    u32 joint_count{};
};

/// geometry.py's `SkinnedMesh`: its pose is `bones`, where texel (row, joint) is that row of the joint's row-major
/// matrix.
struct Skinning {
    using Pose = SkinPose;
    using Buffers = SkinnedBuffers;
    static constexpr const char *pose_binding = "geometry.bones";
    static constexpr const char *previous_binding = "geometry.previous_bones";

    static GeometryKindId kind() { return skinnedMeshKind(); }

    static Result<Buffers, std::string> create(const Geometry &geometry) {
        auto mesh = MeshBuffers::create(geometry);
        if (!mesh) {
            return Err(std::move(mesh).unwrap_err());
        }
        const geometry::SurfaceMesh &surface = *geometryMesh(geometry);
        const geometry::MeshAttributes &store = surface.attributes();
        auto joints = backend::upload(
            gather(store.get(attributes::joint_indices).unwrap().get(), surface.cornerPoints()), vertex_buffer_usage);
        if (!joints) {
            return Err(std::move(joints).unwrap_err());
        }
        auto weights = backend::upload(
            gather(store.get(attributes::joint_weights).unwrap().get(), surface.cornerPoints()), vertex_buffer_usage);
        if (!weights) {
            return Err(std::move(weights).unwrap_err());
        }
        const u32 joint_count =
            geometry.payloadAs<MeshPayload>().expect("a mesh kind derives a MeshPayload").get().jointCount();
        return Ok(SkinnedBuffers{std::move(mesh).unwrap(), std::move(joints).unwrap(), std::move(weights).unwrap(),
                                 joint_count});
    }

    static bool valid(const Buffers &buffers) {
        return buffers.mesh.valid() && buffers.joints != nullptr && buffers.weights != nullptr;
    }

    static Result<Unit, std::string> fits(const Pose &pose, const Buffers &buffers) {
        if (pose.jointCount() < buffers.joint_count) {
            return Err("skinned render proxy needs a pose of at least " + std::to_string(buffers.joint_count) +
                       " joints");
        }
        return Ok(unit);
    }

    static bool sameShape(const Pose &left, const Pose &right) { return left.jointCount() == right.jointCount(); }

    static Texels texels(const Pose &pose) { return {{4, pose.jointCount()}, pose.bones}; }

    static std::string describe(const Pose &pose) {
        return "bones of " + std::to_string(pose.jointCount()) + " joints";
    }

    static Result<Unit, std::string> bind(program::ProgramBindingSet &set, const Buffers &buffers) {
        const u64 corners = buffers.mesh.corners;
        auto bound = buffers.mesh.bind(set, "", nested_mesh_group);
        if (!bound) {
            return bound;
        }
        for (auto skin_bound :
             {set.bind("geometry.joints", backend::table(buffers.joints, VERNON_DATA_I32, {corners, 4})),
              set.bind("geometry.weights", backend::table(buffers.weights, VERNON_DATA_F32, {corners, 4}))}) {
            if (!skin_bound) {
                return skin_bound;
            }
        }
        return Ok(unit);
    }
};

/// A deformed row's mesh, each corner's point and the point's ring, and the embedding of its points, which
/// geometry.py's `DeformedMesh.embedding` reads as four texels per point: its corners, weights, offset and axis.
struct DeformedBuffers {
    MeshBuffers mesh;
    std::shared_ptr<backend::DeviceBuffer> point;
    std::shared_ptr<backend::DeviceBuffer> ring;
    Texture2D embedding;
    /// The particles a pose must provide.
    u32 particles{};
};

/// geometry.py's `DeformedMesh`: its pose is `particles`, one texel per particle.
struct Deforming {
    using Pose = DeformedPose;
    using Buffers = DeformedBuffers;
    static constexpr const char *pose_binding = "geometry.particles";
    static constexpr const char *previous_binding = "geometry.previous_particles";

    static GeometryKindId kind() { return deformedMeshKind(); }

    static Result<Buffers, std::string> create(const Geometry &geometry) {
        auto mesh = MeshBuffers::create(geometry);
        if (!mesh) {
            return Err(std::move(mesh).unwrap_err());
        }
        const geometry::SurfaceMesh &surface = *geometryMesh(geometry);
        const geometry::MeshEmbedding &embedding = geometry.inputAs<DeformedMeshInput>()
                                                       .expect("a deformed mesh is made of a DeformedMeshInput")
                                                       .get()
                                                       .embedding;
        std::vector<i32> points;
        points.reserve(surface.cornerPoints().size());
        for (const geometry::PointIndex point : surface.cornerPoints()) {
            points.push_back(static_cast<i32>(point.value));
        }
        auto point = backend::upload(points, vertex_buffer_usage);
        if (!point) {
            return Err(std::move(point).unwrap_err());
        }
        auto ring = backend::upload(gather(embedding.rings, surface.cornerPoints()), vertex_buffer_usage);
        if (!ring) {
            return Err(std::move(ring).unwrap_err());
        }
        std::vector<Eigen::Vector4f> texels;
        texels.reserve(embedding.pointCount() * 4);
        for (usize at = 0; at < embedding.pointCount(); ++at) {
            texels.push_back(embedding.corners[at].cast<f32>());
            texels.push_back(embedding.weights[at]);
            texels.emplace_back(embedding.offsets[at].x(), embedding.offsets[at].y(), embedding.offsets[at].z(), 0.0F);
            texels.emplace_back(embedding.axes[at].x(), embedding.axes[at].y(), embedding.axes[at].z(), 0.0F);
        }
        auto embedded = texelTexture(packedTexels(texels, 4, embedding_row),
                                     "embedding of " + std::to_string(embedding.pointCount()) + " points");
        if (!embedded) {
            return Err(std::move(embedded).unwrap_err());
        }
        return Ok(DeformedBuffers{std::move(mesh).unwrap(), std::move(point).unwrap(), std::move(ring).unwrap(),
                                  std::move(embedded).unwrap(), embedding.particles});
    }

    static bool valid(const Buffers &buffers) {
        return buffers.mesh.valid() && buffers.point != nullptr && buffers.ring != nullptr && buffers.embedding.valid();
    }

    static Result<Unit, std::string> fits(const Pose &pose, const Buffers &buffers) {
        if (pose.particles.size() != buffers.particles) {
            return Err("deformed render proxy needs a pose of " + std::to_string(buffers.particles) + " particles");
        }
        return Ok(unit);
    }

    static bool sameShape(const Pose &left, const Pose &right) {
        return left.particles.size() == right.particles.size();
    }

    static Texels texels(const Pose &pose) {
        std::vector<Eigen::Vector4f> texels;
        texels.reserve(pose.particles.size());
        for (const Eigen::Vector3f &particle : pose.particles) {
            texels.emplace_back(particle.x(), particle.y(), particle.z(), 1.0F);
        }
        return packedTexels(texels, 1, particle_row);
    }

    static std::string describe(const Pose &pose) { return "particles of " + std::to_string(pose.particles.size()); }

    static Result<Unit, std::string> bind(program::ProgramBindingSet &set, const Buffers &buffers) {
        const u64 corners = buffers.mesh.corners;
        auto bound = buffers.mesh.bind(set, "", nested_mesh_group);
        if (!bound) {
            return bound;
        }
        auto image = programImageBinding(buffers.embedding);
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        for (auto embedding_bound :
             {set.bind("geometry.point", backend::table(buffers.point, VERNON_DATA_I32, {corners})),
              set.bind("geometry.ring", backend::table(buffers.ring, VERNON_DATA_I32, {corners, 4})),
              set.bind("geometry.embedding", image.unwrap())}) {
            if (!embedding_bound) {
                return embedding_bound;
            }
        }
        return Ok(unit);
    }
};

/// A particle row's mesh and each corner's particle.
struct ParticleBuffers {
    MeshBuffers mesh;
    std::shared_ptr<backend::DeviceBuffer> owner;
    /// The particles a pose must provide.
    u32 particles{};
};

/// geometry.py's `ParticleMesh`: its pose is `particles`, as a DeformedMesh's.
struct Particling {
    using Pose = DeformedPose;
    using Buffers = ParticleBuffers;
    static constexpr const char *pose_binding = "geometry.particles";
    static constexpr const char *previous_binding = "geometry.previous_particles";

    static GeometryKindId kind() { return particleMeshKind(); }

    static Result<Buffers, std::string> create(const Geometry &geometry) {
        auto mesh = MeshBuffers::create(geometry);
        if (!mesh) {
            return Err(std::move(mesh).unwrap_err());
        }
        const geometry::SurfaceMesh &surface = *geometryMesh(geometry);
        const ParticleMeshInput &input =
            geometry.inputAs<ParticleMeshInput>().expect("a particle mesh is made of a ParticleMeshInput").get();
        std::vector<i32> owners;
        owners.reserve(surface.cornerPoints().size());
        for (const geometry::PointIndex point : surface.cornerPoints()) {
            owners.push_back(static_cast<i32>(input.owners[point.value]));
        }
        auto owner = backend::upload(owners, vertex_buffer_usage);
        if (!owner) {
            return Err(std::move(owner).unwrap_err());
        }
        return Ok(ParticleBuffers{std::move(mesh).unwrap(), std::move(owner).unwrap(), input.particles});
    }

    static bool valid(const Buffers &buffers) { return buffers.mesh.valid() && buffers.owner != nullptr; }

    static Result<Unit, std::string> fits(const Pose &pose, const Buffers &buffers) {
        if (pose.particles.size() != buffers.particles) {
            return Err("particle render proxy needs a pose of " + std::to_string(buffers.particles) + " particles");
        }
        return Ok(unit);
    }

    static bool sameShape(const Pose &left, const Pose &right) { return Deforming::sameShape(left, right); }

    static Texels texels(const Pose &pose) { return Deforming::texels(pose); }

    static std::string describe(const Pose &pose) { return Deforming::describe(pose); }

    static Result<Unit, std::string> bind(program::ProgramBindingSet &set, const Buffers &buffers) {
        auto bound = buffers.mesh.bind(set, "", nested_mesh_group);
        if (!bound) {
            return bound;
        }
        return set.bind("geometry.owner", backend::table(buffers.owner, VERNON_DATA_I32, {buffers.mesh.corners}));
    }
};

template <typename Traits> class PosedMeshMirror;

/// What draws a kind whose proxies each bind a pose of their own as a texture, and the pose their previous frame drew,
/// beside their row's buffers: geometry sets live here, one per proxy.
template <typename Traits> class PosedMeshState final : public GeometryKindState {
public:
    using Pose = typename Traits::Pose;
    using Buffers = typename Traits::Buffers;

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
            if (entry->kind_data == nullptr || entry->previous_kind_data == nullptr || entry->buffers == nullptr ||
                !entry->pose.valid() || !entry->previous_pose.valid() || entry->set == nullptr) {
                return Err(
                    std::string("pose mirror row has no pose, previous pose, buffers, textures or geometry set"));
            }
            geometry_sets.insert(entry->set.get());
        }
        return Ok(unit);
    }

    /// The geometry set `proxy` draws `buffers` with, mirroring its pose first if it changed.
    Result<const SealedSet *, std::string>
    poseSet(const RenderProxy &proxy, const std::shared_ptr<const Buffers> &buffers, GeometryPassContext &context) {
        if (poses_.size() <= proxy.handle.index) {
            poses_.resize(proxy.handle.index + 1);
        }
        Option<PoseMirror> &entry = poses_[proxy.handle.index];
        const auto *pose = dynamic_cast<const Pose *>(proxy.kind_data.get());
        if (entry && pose != nullptr && entry->buffers == buffers &&
            (entry->kind_data != proxy.kind_data || entry->previous_kind_data != proxy.previous_kind_data) &&
            Traits::sameShape(*pose, *dynamic_cast<const Pose *>(entry->kind_data.get()))) {
            // A pose of the same shape writes into the textures the set binds, so the set, and the batches and
            // recordings naming it, survive an animation. The upload is in queue order: frames in flight still read
            // the old pose.
            if (entry->kind_data != proxy.kind_data) {
                auto written = writeTexels(entry->pose, Traits::texels(*pose), Traits::describe(*pose));
                if (!written) {
                    return Err(std::move(written).unwrap_err());
                }
                context.countKindDataUpload();
            }
            const Pose &previous = previousPose(proxy, *pose);
            auto written = writeTexels(entry->previous_pose, Traits::texels(previous), Traits::describe(previous));
            if (!written) {
                return Err(std::move(written).unwrap_err());
            }
            entry->kind_data = proxy.kind_data;
            entry->previous_kind_data = proxy.previous_kind_data;
        }
        if (!entry || entry->kind_data != proxy.kind_data || entry->previous_kind_data != proxy.previous_kind_data ||
            entry->buffers != buffers) {
            auto mirrored = mirrorPose(proxy, buffers, context);
            if (!mirrored) {
                return Err(std::move(mirrored).unwrap_err());
            }
            entry = std::move(mirrored).unwrap();
        }
        return Ok<const SealedSet *>(&entry->set);
    }

private:
    /// The textures and geometry set of one proxy, current while its pose, its previous frame's pose and its row's
    /// buffers are the ones held here. Holding them keeps their addresses from being reused while they are compared.
    struct PoseMirror {
        std::shared_ptr<const GeometryKindData> kind_data;
        std::shared_ptr<const GeometryKindData> previous_kind_data;
        std::shared_ptr<const Buffers> buffers;
        Texture2D pose;
        /// The previous frame's pose, which the motion of the surface is measured from.
        Texture2D previous_pose;
        SealedSet set;
    };

    /// The pose the proxy had at the previous frame; its current one when the previous pose had another shape, which
    /// then shows no motion of its own.
    static const Pose &previousPose(const RenderProxy &proxy, const Pose &pose) {
        const auto *previous = dynamic_cast<const Pose *>(proxy.previous_kind_data.get());
        return previous != nullptr && Traits::sameShape(*previous, pose) ? *previous : pose;
    }

    /// New textures and a new set, for a proxy's first pose or one of another shape: the sets retain the old textures
    /// until the frames that read them retire.
    static Result<PoseMirror, std::string>
    mirrorPose(const RenderProxy &proxy, const std::shared_ptr<const Buffers> &buffers, GeometryPassContext &context) {
        const auto *pose = dynamic_cast<const Pose *>(proxy.kind_data.get());
        if (pose == nullptr) {
            return Err(Traits::kind()->name() + " render proxy has no pose");
        }
        if (auto fits = Traits::fits(*pose, *buffers); !fits) {
            return Err(std::move(fits).unwrap_err());
        }
        auto pipeline = context.depthPipeline(Traits::kind());
        if (!pipeline) {
            return Err(std::move(pipeline).unwrap_err());
        }
        auto texture = texelTexture(Traits::texels(*pose), Traits::describe(*pose));
        if (!texture) {
            return Err(std::move(texture).unwrap_err());
        }
        const Pose &previous = previousPose(proxy, *pose);
        auto previous_texture = texelTexture(Traits::texels(previous), Traits::describe(previous));
        if (!previous_texture) {
            return Err(std::move(previous_texture).unwrap_err());
        }
        PoseMirror mirror{proxy.kind_data,
                          proxy.previous_kind_data,
                          buffers,
                          std::move(texture).unwrap(),
                          std::move(previous_texture).unwrap(),
                          nullptr};
        auto image = programImageBinding(mirror.pose);
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        auto previous_image = programImageBinding(mirror.previous_pose);
        if (!previous_image) {
            return Err(std::move(previous_image).unwrap_err());
        }
        program::ProgramBindingSet set(pipeline.unwrap()->program);
        auto bound = Traits::bind(set, *buffers);
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
        for (auto pose_bound : {set.bind(Traits::pose_binding, image.unwrap()),
                                set.bind(Traits::previous_binding, previous_image.unwrap())}) {
            if (!pose_bound) {
                return Err(std::move(pose_bound).unwrap_err());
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

/// A posed row draws with a set per proxy, which binds the proxy's pose, so its geometry sets live in the state.
template <typename Traits> class PosedMeshMirror final : public GeometryRowMirror {
public:
    PosedMeshMirror(PosedMeshState<Traits> &state, std::shared_ptr<const typename Traits::Buffers> buffers)
        : state_(state), buffers_(std::move(buffers)) {}

    program::ProgramIndexedDraw draw(const GeometrySection &section) const override {
        return buffers_->mesh.draw(section);
    }

    Result<const SealedSet *, std::string> geometrySet(const RenderProxy &proxy,
                                                       GeometryPassContext &context) override {
        return state_.poseSet(proxy, buffers_, context);
    }

    Result<Unit, std::string> validate(LiveSets &) const override {
        if (buffers_ == nullptr || !Traits::valid(*buffers_)) {
            return Err(Traits::kind()->name() + " mirror has no mesh or kind buffers");
        }
        return Ok(unit);
    }

private:
    PosedMeshState<Traits> &state_;
    std::shared_ptr<const typename Traits::Buffers> buffers_;
};

template <typename Traits>
Result<std::unique_ptr<GeometryRowMirror>, std::string> PosedMeshState<Traits>::mirror(const Geometry &geometry,
                                                                                       GeometryPassContext &) {
    auto buffers = Traits::create(geometry);
    if (!buffers) {
        return Err(std::move(buffers).unwrap_err());
    }
    return Ok<std::unique_ptr<GeometryRowMirror>>(
        std::make_unique<PosedMeshMirror<Traits>>(*this, std::make_shared<const Buffers>(std::move(buffers).unwrap())));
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
    return fromRows(gather(mesh.positions(), mesh.cornerPoints()), store.get(attributes::normal).unwrap().get(),
                    store.get(attributes::tangent).unwrap().get(), store.get(attributes::uv0).unwrap().get(),
                    cornerColors(mesh), meshIndices(geometry));
}

Result<MeshBuffers, std::string> MeshBuffers::placeholder() {
    return fromRows({Eigen::Vector3f::Zero()}, {Eigen::Vector3f::UnitZ()}, {Eigen::Vector4f(1.0F, 0.0F, 0.0F, 1.0F)},
                    {Eigen::Vector2f::Zero()}, {Eigen::Vector4f::Ones()}, {0});
}

Result<Unit, std::string> MeshBuffers::bind(program::ProgramBindingSet &bindings, const std::string &prefix,
                                            const std::string &group) const {
    const std::string bound_group = prefix + group;
    for (auto bound : {bindings.bind(bound_group + "position", backend::table(position, VERNON_DATA_F32, {corners, 3})),
                       bindings.bind(bound_group + "normal", backend::table(normal, VERNON_DATA_F32, {corners, 3})),
                       bindings.bind(bound_group + "tangent", backend::table(tangent, VERNON_DATA_F32, {corners, 4})),
                       bindings.bind(bound_group + "uv0", backend::table(uv0, VERNON_DATA_F32, {corners, 2})),
                       bindings.bind(bound_group + "color0", backend::table(color0, VERNON_DATA_F32, {corners, 4}))}) {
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
    return std::make_unique<MeshPasses<PosedMeshState<Skinning>>>(skinnedMeshKind());
}

std::unique_ptr<const GeometryKindPasses> makeDeformedMeshPasses() {
    return std::make_unique<MeshPasses<PosedMeshState<Deforming>>>(deformedMeshKind());
}

std::unique_ptr<const GeometryKindPasses> makeParticleMeshPasses() {
    return std::make_unique<MeshPasses<PosedMeshState<Particling>>>(particleMeshKind());
}

} // namespace detail

} // namespace vernon::render
