#ifndef VERNON_GEOMETRY_WELD_H
#define VERNON_GEOMETRY_WELD_H

#include "geometry/surface_mesh/mesh_operator.h"

namespace vernon::geometry {

/// \brief Merges each point into the lowest-indexed earlier kept point at most `distance` away whose other point
/// attributes are equal, so welding never loses point data; corner attributes (split normals and uvs) travel with
/// the corners. Kept points do not move, so clusters do not drift along chains of close points. Faces the merge
/// makes degenerate are dropped (`SurfaceMesh::remapPoints`).
class Weld final : public MeshOperator {
public:
    explicit Weld(f32 distance) : distance_(distance) {}

    std::string name() const override { return "Weld"; }
    std::vector<AttributeKey> reads() const override;
    std::vector<AttributeKey> writes() const override { return {}; }
    bool navigatesAdjacency() const override { return false; }
    Result<Unit, std::string> run(SurfaceMesh &mesh) const override;

private:
    f32 distance_;
};

} // namespace vernon::geometry

#endif
