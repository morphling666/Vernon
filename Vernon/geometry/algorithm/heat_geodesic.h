#ifndef VERNON_GEOMETRY_HEAT_GEODESIC_H
#define VERNON_GEOMETRY_HEAT_GEODESIC_H

#include "geometry/surface_mesh/mesh_operator.h"

namespace vernon::geometry {

/// \brief Approximate geodesic distance from the source points by the heat method (Crane, Weischedel and Wardetzky
/// 2013), written as a point f32 attribute. Points of components without a source get +infinity. Needs a triangle
/// mesh without zero-area faces.
class HeatGeodesicDistance final : public MeshOperator {
public:
    explicit HeatGeodesicDistance(std::vector<PointIndex> sources, std::string attribute = "geodesic_distance")
        : sources_(std::move(sources)), attribute_(std::move(attribute)) {}

    std::string name() const override { return "HeatGeodesicDistance"; }
    std::vector<AttributeKey> reads() const override;
    std::vector<AttributeKey> writes() const override;
    bool navigatesAdjacency() const override { return false; }
    Result<Unit, std::string> run(SurfaceMesh &mesh) const override;

private:
    std::vector<PointIndex> sources_;
    std::string attribute_;
};

} // namespace vernon::geometry

#endif
