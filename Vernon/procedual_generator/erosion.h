#ifndef EROSION_H
#define EROSION_H

#include "geometry/volume_mesh/polygon_mesh.h"

namespace vernon {

class Erosion {
    enum ErosionType { THERMAL_EROSION = 0, HYDRAULIC_EROSION = 1 };

public:
    Erosion(std::shared_ptr<geometry::PolygonMesh> &m, std::vector<float> &h, std::vector<Eigen::Vector3f> &pos,
            std::vector<float> &lift, int sim_step);
    void run();

protected:
    void thermalErosion(int node_index);
    void hydraulicErosion(int node_index);
    int step;
    std::shared_ptr<geometry::PolygonMesh> mesh;
    std::vector<Eigen::Vector3f> nodes_position;
    std::vector<float> water_volume;
    std::vector<float> sediment;
    std::vector<float> uplift;
};

} // namespace vernon
#endif
