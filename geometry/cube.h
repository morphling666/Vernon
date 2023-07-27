#ifndef CUBE_H
#define CUBE_H

#include "mesh/polygon_mesh.h"

namespace Vernon {

class Cube : public PolygonMesh {
public:
    Cube(Primitive *parent_ = nullptr);
    Cube(float w, float h, float d, Primitive *parent_ = nullptr);
    Cube(const Eigen::Vector3f &size, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero(),
         Primitive *parent_ = nullptr);
    void changeToCoordinatesShader();
    void renderAsCoordinates(const Eigen::Vector3f &rgb);
    void quadMesh();
    void triangleMesh();
    ~Cube();

private:
    Shader coord_shader;
    float width;
    float height;
    float depth;
    Eigen::Vector3f cube_vertex[8] = {
        {-0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, 0.5f}, {0.5f, -0.5f, 0.5f}, {0.5f, -0.5f, -0.5f},

        {-0.5f, 0.5f, -0.5f},  {-0.5f, 0.5f, 0.5f},  {0.5f, 0.5f, 0.5f},  {0.5f, 0.5f, -0.5f},
    };
};

} // namespace Vernon

#endif
