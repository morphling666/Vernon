#ifndef VERNON_GEOMETRY_UNWRAP_UVS_H
#define VERNON_GEOMETRY_UNWRAP_UVS_H

#include "geometry/surface_mesh/mesh_operator.h"

namespace vernon::geometry {

/// \brief Corner uv0 from a bijective parameterization (`parameterizeBijective`) of each face-connected chart; the
/// charts' bounding boxes are packed into rows and the whole layout is scaled into [0, 1]^2, so no two triangles
/// overlap in uv. Every chart must already be a disk, possibly with holes: closed or non-manifold charts and
/// inconsistent orientation are errors, as the operator does not cut seams.
class UnwrapUVs final : public MeshOperator {
public:
    std::string name() const override { return "UnwrapUVs"; }
    std::vector<AttributeKey> reads() const override;
    std::vector<AttributeKey> writes() const override;
    bool navigatesAdjacency() const override { return true; }
    Result<Unit, std::string> run(SurfaceMesh &mesh) const override;
};

} // namespace vernon::geometry

#endif
