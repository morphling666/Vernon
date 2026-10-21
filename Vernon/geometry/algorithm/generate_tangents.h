#ifndef VERNON_GEOMETRY_GENERATE_TANGENTS_H
#define VERNON_GEOMETRY_GENERATE_TANGENTS_H

#include "geometry/surface_mesh/mesh_operator.h"

namespace vernon::geometry {

/// \brief Corner tangents by Lengyel's method over `SurfaceMesh::faceTriangles`. Corners
/// with equal point, normal and uv share one tangent, as they would share one vertex of a split vertex stream.
class GenerateTangents final : public MeshOperator {
public:
    std::string name() const override { return "GenerateTangents"; }
    std::vector<AttributeKey> reads() const override;
    std::vector<AttributeKey> writes() const override;
    bool navigatesAdjacency() const override { return false; }
    Result<Unit, std::string> run(SurfaceMesh &mesh) const override;
};

} // namespace vernon::geometry

#endif
