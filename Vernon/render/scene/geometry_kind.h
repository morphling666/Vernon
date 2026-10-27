#ifndef VERNON_RENDER_GEOMETRY_KIND_H
#define VERNON_RENDER_GEOMETRY_KIND_H

#include "geometry/common/bound.hpp"
#include "geometry/surface_mesh/mesh_attributes.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Geometry>

#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::render {

/// The faces of one material slot: a range of the triangles the row's kind draws.
struct GeometrySection {
    u32 first_index{};
    u32 index_count{};
    /// The material slot of the faces; sections ascend by slot, and a slot without faces has none.
    u32 slot{};

    friend bool operator==(const GeometrySection &left, const GeometrySection &right) {
        return left.first_index == right.first_index && left.index_count == right.index_count &&
               left.slot == right.slot;
    }
    friend bool operator!=(const GeometrySection &left, const GeometrySection &right) { return !(left == right); }
};

/// How a geometry's content changes. A Static row changes only through `GeometryTable::set`, a new revision drawn from
/// new device buffers. A Dynamic row, of a kind that allows it, also takes `GeometryTable::write`, which keeps its
/// revision and buffer sizes and is uploaded into the row's device buffers in place, only the columns that changed.
enum class GeometryUsage : u8 { Static, Dynamic };

/// What a description hands its kind to make a row of, such as a mesh. Immutable once shared.
struct GeometryInput {
    virtual ~GeometryInput() = default;
};

/// What a kind derives from an input beyond the common row fields, such as triangle indices.
struct GeometryPayload {
    virtual ~GeometryPayload() = default;
};

/// Per-proxy data a kind draws with, such as a skin pose. Immutable once shared: new data is a new object, so
/// consumers may key mirrors by its address while holding it.
struct GeometryKindData {
    virtual ~GeometryKindData() = default;
    /// Checks what the data holds, whatever geometry it is drawn with.
    virtual Result<Unit, std::string> validate() const = 0;
};

class GeometryKind;
/// A registered kind; equal ids are the same kind.
using GeometryKindId = const GeometryKind *;

struct GeometryDesc {
    GeometryKindId kind{};
    /// Of the type the kind takes.
    std::shared_ptr<const GeometryInput> input;
    GeometryUsage usage{GeometryUsage::Static};
};

/// A row of drawable geometry: what its kind made of a description.
struct Geometry {
    GeometryKindId kind{};
    std::shared_ptr<const GeometryInput> input;
    std::vector<GeometrySection> sections;
    /// Bind-pose bounds of what the sections draw, in the space the kind's vertex stage places them in.
    geometry::AxisAlignedBound3f bounds;
    GeometryUsage usage{GeometryUsage::Static};
    /// The `GeometryTable::write`s since the row's revision; always 0 for a Static row.
    u64 writes{};
    /// Null for kinds that derive nothing beyond the common fields.
    std::shared_ptr<const GeometryPayload> payload;

    /// The input as `T`, none if it is another type.
    template <typename T> ConstOptionRef<T> inputAs() const { return downcast<T>(input.get()); }
    /// The payload as `T`, none if it is another type.
    template <typename T> ConstOptionRef<T> payloadAs() const { return downcast<T>(payload.get()); }

private:
    template <typename T, typename Base> static ConstOptionRef<T> downcast(const Base *base) {
        const T *derived = dynamic_cast<const T *>(base);
        return derived != nullptr ? ConstOptionRef<T>(std::cref(*derived)) : none;
    }
};

/// The common fields a kind derives from an input.
struct GeometryContent {
    std::vector<GeometrySection> sections;
    geometry::AxisAlignedBound3f bounds;
    std::shared_ptr<const GeometryPayload> payload;
};

/// What the CPU tables know of one geometry binding group, a Program variant axis of every raster context. Each kind
/// registers once per process under its vertex group's type identity; what draws its rows registers separately, with
/// the frame. `geometry.py`'s GEOMETRY_KINDS are the built-ins.
class GeometryKind {
public:
    GeometryKind(std::string name, std::string surface_data);
    virtual ~GeometryKind() = default;
    GeometryKind(const GeometryKind &) = delete;
    GeometryKind &operator=(const GeometryKind &) = delete;

    /// The type identity of the vertex group, the GEOMETRY of every context, and the key of the registry.
    const std::string &name() const { return name_; }
    /// The type identity of the surface data group, the GEOMETRY_DATA of the contexts that read the surface.
    const std::string &surfaceData() const { return surface_data_; }

    /// Checks `input` and derives a row's sections, bind-pose bounds and payload.
    virtual Result<GeometryContent, std::string> make(const GeometryInput &input) const = 0;
    /// Whether rows may be Dynamic; such a kind overrides `checkWrite`.
    virtual bool dynamic() const { return false; }
    /// Checks that `next`, made of a new input, can replace Dynamic `current` in its device buffers.
    virtual Result<Unit, std::string> checkWrite(const Geometry &current, const Geometry &next) const;
    /// Whether two payloads `make` derived are equal; either may be null.
    virtual bool samePayload(const GeometryPayload *left, const GeometryPayload *right) const;
    /// Local bounds of `geometry` drawn with `kind_data`, after checking that the data fits the geometry. By
    /// default a kind takes no kind data and draws its bind-pose bounds.
    virtual Result<geometry::AxisAlignedBound3f, std::string> kindDataBounds(const Geometry &geometry,
                                                                             const GeometryKindData *kind_data) const;
    /// The mesh attributes an input of this kind reads, for producers that cook meshes; empty for kinds not made of
    /// a mesh.
    virtual std::vector<geometry::AttributeKey> meshAttributes() const { return {}; }

private:
    std::string name_;
    std::string surface_data_;
};

/// Registers `kind` for the process under its name, which must be free.
Result<GeometryKindId, std::string> registerGeometryKind(std::unique_ptr<const GeometryKind> kind);
/// The kind registered under `name`.
Result<GeometryKindId, std::string> geometryKind(std::string_view name);
/// Every registered kind, by name.
std::vector<GeometryKindId> geometryKinds();

} // namespace vernon::render

#endif
