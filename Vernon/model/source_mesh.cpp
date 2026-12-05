#include "model/source_mesh.h"

#include <algorithm>
#include <type_traits>

namespace vernon {
namespace {

using geometry::AttributeDomain;
using geometry::AttributeKey;
using geometry::MeshAttributes;
using geometry::SurfaceMesh;
namespace attributes = geometry::attributes;

/// Tags of the element types a column may hold; stored, so values never change meaning.
enum class ElementType : u8 { U32, I32, F32, Vector2f, Vector3f, Vector4f, Vector4i, Strings };

template <typename T> struct IsVector : std::false_type {};
template <typename T, int N> struct IsVector<Eigen::Matrix<T, N, 1>> : std::true_type {};

/// Per-element vectors as the columns of one matrix, which serializes as one block rather than a vector of matrices
/// each led by its shape.
template <typename T> void putValues(BinarySerializer &out, const std::vector<T> &values) {
    if constexpr (IsVector<T>::value) {
        Eigen::Matrix<typename T::Scalar, T::RowsAtCompileTime, Eigen::Dynamic> matrix(
            T::RowsAtCompileTime, static_cast<Eigen::Index>(values.size()));
        for (usize index = 0; index < values.size(); ++index) {
            matrix.col(static_cast<Eigen::Index>(index)) = values[index];
        }
        out << matrix;
    } else {
        out << values;
    }
}

template <typename T> std::vector<T> takeValues(ArtifactDecoder &in) {
    if constexpr (IsVector<T>::value) {
        const auto matrix = in.take<Eigen::Matrix<typename T::Scalar, T::RowsAtCompileTime, Eigen::Dynamic>>();
        std::vector<T> values(static_cast<usize>(matrix.cols()));
        for (usize index = 0; index < values.size(); ++index) {
            values[index] = matrix.col(static_cast<Eigen::Index>(index));
        }
        return values;
    } else {
        return in.take<std::vector<T>>();
    }
}

/// Calls `visit(tag, T{})` for the element type `tag` names; false for an unknown tag.
template <typename Visit> bool visitType(ElementType tag, Visit &&visit) {
    switch (tag) {
    case ElementType::U32:
        visit(u32{});
        return true;
    case ElementType::I32:
        visit(i32{});
        return true;
    case ElementType::F32:
        visit(f32{});
        return true;
    case ElementType::Vector2f:
        visit(Eigen::Vector2f{});
        return true;
    case ElementType::Vector3f:
        visit(Eigen::Vector3f{});
        return true;
    case ElementType::Vector4f:
        visit(Eigen::Vector4f{});
        return true;
    case ElementType::Vector4i:
        visit(Eigen::Vector4i{});
        return true;
    case ElementType::Strings:
        visit(geometry::StringList{});
        return true;
    }
    return false;
}

constexpr ElementType element_types[] = {ElementType::U32,      ElementType::I32,      ElementType::F32,
                                         ElementType::Vector2f, ElementType::Vector3f, ElementType::Vector4f,
                                         ElementType::Vector4i, ElementType::Strings};

/// The order elements of `domain` are stored in: what `fromPolygons` numbers them by for corners and edges, their own
/// order otherwise (empty).
struct StoredOrder {
    std::vector<u32> corners;
    std::vector<u32> edges;
};

StoredOrder storedOrder(const SurfaceMesh &mesh) {
    StoredOrder order;
    order.corners.reserve(mesh.cornerCount());
    std::vector<bool> seen(mesh.edgeCount(), false);
    for (const geometry::FaceIndex face : mesh.faces()) {
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            order.corners.push_back(corner.value);
            const u32 edge = mesh.cornerEdge(corner).value;
            if (!seen[edge]) {
                seen[edge] = true;
                order.edges.push_back(edge);
            }
        }
    }
    return order;
}

} // namespace

Result<Unit, std::string> SourceMesh::validate() const {
    if (auto valid = mesh.validate(); !valid) {
        return valid;
    }
    if (storedOrder(mesh).edges.size() != mesh.edgeCount()) {
        return Err(std::string("the mesh has edges outside its faces, which a source mesh does not store"));
    }
    const bool jointed =
        mesh.attributes().has(attributes::joint_indices.name) && mesh.attributes().has(attributes::joint_weights.name);
    if (jointed != skin.has_value()) {
        return Err(std::string(jointed ? "the mesh has joint weights but no skin naming their bones"
                                       : "the mesh has a skin but no joint indices and weights"));
    }
    if (skin && skin->bones.size() != skin->inverse_binds.size()) {
        return Err(std::string("the skin does not hold one inverse bind per bone"));
    }
    return Ok(unit);
}

Result<Unit, std::string> encodeSource(BinarySerializer &out, const SourceMesh &source) {
    const SurfaceMesh &mesh = source.mesh;
    const StoredOrder order = storedOrder(mesh);
    std::vector<u32> face_sizes;
    std::vector<u32> corner_points;
    face_sizes.reserve(mesh.faceCount());
    corner_points.reserve(order.corners.size());
    for (const geometry::FaceIndex face : mesh.faces()) {
        face_sizes.push_back(static_cast<u32>(mesh.faceSize(face)));
    }
    for (const u32 corner : order.corners) {
        corner_points.push_back(mesh.cornerPoint(geometry::CornerIndex(corner)).value);
    }
    putValues(out, mesh.positions());
    out << face_sizes << corner_points;

    std::vector<AttributeKey> keys = mesh.attributes().keys();
    keys.erase(std::remove_if(keys.begin(), keys.end(),
                              [](const AttributeKey &key) { return key.name == attributes::position.name; }),
               keys.end());
    std::sort(keys.begin(), keys.end());
    putCount(out, keys.size());
    for (const AttributeKey &key : keys) {
        const std::vector<u32> *stored = key.domain == AttributeDomain::Corner ? &order.corners
                                         : key.domain == AttributeDomain::Edge ? &order.edges
                                                                               : nullptr;
        bool put = false;
        for (const ElementType tag : element_types) {
            visitType(tag, [&](auto zero) {
                using T = decltype(zero);
                const auto values = mesh.attributes().get<T>(key.name);
                if (put || !values) {
                    return;
                }
                put = true;
                out << key.name << static_cast<u8>(key.domain) << static_cast<u8>(tag);
                if (stored == nullptr) {
                    putValues(out, values->get());
                    return;
                }
                std::vector<T> ordered;
                ordered.reserve(stored->size());
                for (const u32 element : *stored) {
                    ordered.push_back(values->get()[element]);
                }
                putValues(out, ordered);
            });
        }
        if (!put) {
            return Err(describe(key) + " holds an element type a source mesh does not store");
        }
    }
    putFlag(out, source.skin.has_value());
    if (source.skin) {
        out << source.skin->bones << source.skin->inverse_binds;
    }
    return Ok(unit);
}

void decodeSource(ArtifactDecoder &in, SourceMesh &source, u16 /*version*/) {
    std::vector<Eigen::Vector3f> positions = takeValues<Eigen::Vector3f>(in);
    const auto face_sizes = in.take<std::vector<u32>>();
    const auto corner_points = in.take<std::vector<u32>>();
    if (in.failed()) {
        return;
    }
    std::vector<geometry::PointIndex> points(corner_points.begin(), corner_points.end());
    auto built = SurfaceMesh::fromPolygons(std::move(positions), face_sizes, points);
    if (!built) {
        in.fail("the mesh: " + built.unwrap_err());
        return;
    }
    source.mesh = std::move(built).unwrap();
    MeshAttributes &columns = source.mesh.attributes();
    for (usize index = 0, count = in.count(); index < count && !in.failed(); ++index) {
        const auto name = in.take<std::string>();
        const u8 domain = in.take<u8>();
        const u8 tag = in.take<u8>();
        if (in.failed()) {
            return;
        }
        // Reserved columns, the mesh's own topology, are named with a leading '.' and are never stored.
        if (domain > static_cast<u8>(AttributeDomain::Mesh) || name == attributes::position.name || name.empty() ||
            name.front() == '.') {
            in.fail("the mesh holds a column '" + name + "' that is no attribute");
            return;
        }
        const AttributeKey key{name, static_cast<AttributeDomain>(domain)};
        const bool known = visitType(static_cast<ElementType>(tag), [&](auto zero) {
            using T = decltype(zero);
            std::vector<T> values = takeValues<T>(in);
            if (in.failed()) {
                return;
            }
            if (values.size() != columns.size(key.domain)) {
                in.fail(describe(key) + " does not hold a value per element");
                return;
            }
            if (auto added = columns.add<T>(key.name, key.domain); !added) {
                in.fail(describe(key) + ": " + added.unwrap_err());
                return;
            }
            columns.writable<T>(key).expect("the column was just added").get() = std::move(values);
        });
        if (!known) {
            in.fail(describe(key) + " holds an unknown element type");
            return;
        }
    }
    if (in.flag()) {
        MeshSkin &skin = source.skin.emplace();
        skin.bones = in.take<std::vector<std::string>>();
        skin.inverse_binds = in.take<std::vector<Eigen::Matrix4d>>();
    }
}

} // namespace vernon
