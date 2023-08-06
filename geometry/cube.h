#ifndef CUBE_H
#define CUBE_H

#include "mesh/polygon_mesh.h"

namespace Vernon {
namespace Geometry {
class Cube : public PolygonMesh {
public:
    Cube();
    Cube(float w, float h, float d);
    Cube(const Eigen::Vector3f &size, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero());
    void changeToCoordinatesShader();
    void renderAsCoordinates(const Eigen::Vector3f &rgb);
    void quadMesh();
    void triangleMesh();
    ~Cube();

private:
    Render::Shader coord_shader;
    float width;
    float height;
    float depth;
    Eigen::Vector3f cube_vertex[8] = {
        {-0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, 0.5f}, {0.5f, -0.5f, 0.5f}, {0.5f, -0.5f, -0.5f},

        {-0.5f, 0.5f, -0.5f},  {-0.5f, 0.5f, 0.5f},  {0.5f, 0.5f, 0.5f},  {0.5f, 0.5f, -0.5f},
    };
};

} // namespace Geometry
} // namespace Vernon

#endif
