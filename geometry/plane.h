#ifndef PLANE_H
#define PLANE_H

#include "mesh/polygon_mesh.h"
#include "mesh/triangle_mesh.h"

namespace Vernon {
namespace Geometry {
class Plane : public PolygonMesh {
public:
    Plane();
    Plane(const std::string &filename, int m_level = 1, int n_level = 1);
    Plane(float m, float n, int m_level = 1, int n_level = 1);
    Plane(float m, float n, int m_level, int n_level, const std::vector<std::vector<float>> &heights);
    void resize(float m, float n);
    int MLevel() const { return M_level; }
    int NLevel() const { return N_level; }
    void constructPlane();
    ~Plane() {}

protected:
    int M_level;
    int N_level;
    float M;
    float N;
    std::vector<std::vector<float>> height_map;
};
} // namespace Geometry
} // namespace Vernon

#endif
