#ifndef VERNON_HEAT_FLOW_METHOD_H
#define VERNON_HEAT_FLOW_METHOD_H

#include <unordered_map>

namespace Vernon {
namespace Geometry {

class PolygonMesh;
// class SurfaceMesh;

struct HeatFlowBasedMethod {
    float time_step;
    float heat_miu;
    float distance;
};

/// \brief algorithm to get geodesic distance on surface mesh.
/// refer to siggraph13 paper: A New Approach to Computing Distance Based on
/// estimate geodesic distance with Heat Flow method
class HeatFlowMethod {
public:
    HeatFlowMethod(PolygonMesh *mesh);
    void geodesicDistance(int vertex_id);

private:
    // heat method for geodisc distance
    std::unordered_map<int, HeatFlowBasedMethod> heat;
    PolygonMesh *_mesh;
};

} // namespace Geometry
} // namespace Vernon
#endif