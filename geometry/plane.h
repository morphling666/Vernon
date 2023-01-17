#ifndef PLANE_H
#define PLANE_H

#include "mesh/polygon_mesh.h"
#include "mesh/triangle_mesh.h"

namespace Vernon {

class Plane : public PolygonMesh {
public:
    Plane();
    Plane(size_t m, size_t n, size_t m_res = 1, size_t n_res = 1);
    Plane(size_t m, size_t n, size_t m_res, size_t n_res, const std::vector<std::vector<float>> &heights);
    void resize(size_t m, size_t n);
    void constructPlane(size_t m_res, size_t n_res);
    ~Plane() {}
    std::vector<std::vector<float>> height_map;
    size_t M;
    size_t N;
    TextureEntry texture;
};

} // namespace Vernon

#endif
