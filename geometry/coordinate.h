#ifndef COORDINATE_H
#define COORDINATE_H

#include "cube.h"
#include "mesh/polygon_mesh.h"

namespace Vernon {
namespace Geometry {

class Coordinator : public PolygonMesh {
public:
    Coordinator();
    void setColor(const Eigen::Vector3f &rgb);
    void renderFace() override;

private:
    Eigen::Vector3f color;
    Render::Shader coord_shader;
};

class Rotator : public PolygonMesh {
public:
    Rotator();
    void setColor(const Eigen::Vector3f &rgb);
    void renderFace() override;

private:
    Eigen::Vector3f color;
    Render::Shader coord_shader;
};

} // namespace Geometry

enum CoordinateActiveComponent { COMPONENT_NONE, COMPONENT_X, COMPONENT_Y, COMPONENT_Z, COMPONENT_CENTER };

class CoordinateComponentor {
public:
    CoordinateComponentor(Scene *sc = nullptr);
    void setTransform(const Utils::Transform &transform);
    void updateOrigin(const Eigen::Vector3f &o);
    void addToScene(Scene *sc);
    void render();
    void highlightHitComponent(Utils::Ray3f &ray);
    void resetStatus();
    // reset to origin = (0,0,0), coord_x=(1,0,0), coord_y=(0,1,0), coord_z=(0,0,1)
    void resetCoordinate();
    void switchComponentMode(CoordinateMode mod) { mode = mod; }
    Eigen::Matrix4f toRotationMatrix() {
        Eigen::Matrix4f rot(Eigen::Matrix4f::Identity());
        for (int i = 0; i < 3; ++i) {
            rot(i, 0) = coord_x(i);
            rot(i, 1) = coord_y(i);
            rot(i, 2) = coord_z(i);
        }
        return rot;
    }
    Eigen::Matrix4f updateMove(const Eigen::Vector2f &screen_offset);
    Eigen::Matrix4f updateScale(const Eigen::Vector2f &screen_offset);
    Eigen::Matrix4f updateRotate(const Eigen::Vector2f &screen_offset);
    Eigen::Matrix4f updatePosition(const Eigen::Vector2f &screen_offset);
    void updateActiveComponent(Utils::Ray3f &ray);
    Geometry::Cube cube_center;
    // scale_coord object
    Geometry::Cube cube_x;
    Geometry::Cube cube_y;
    Geometry::Cube cube_z;
    Geometry::Cube scale_x;
    Geometry::Cube scale_y;
    Geometry::Cube scale_z;
    // move_coord object
    Geometry::Coordinator move_x;
    Geometry::Coordinator move_y;
    Geometry::Coordinator move_z;
    // rotate_coord object
    Geometry::Rotator rotate_x;
    Geometry::Rotator rotate_y;
    Geometry::Rotator rotate_z;
    CoordinateMode mode;
    // world coordinate
    Eigen::Vector3f origin;
    Eigen::Vector3f coord_x;
    Eigen::Vector3f coord_y;
    Eigen::Vector3f coord_z;
    bool is_fixed;

    Scene *scene = NULL;
    CoordinateActiveComponent active_component = COMPONENT_NONE;
    CoordinateActiveComponent hit_component = COMPONENT_NONE;

    Eigen::Matrix4f translate_mat;
    Eigen::Matrix4f scale_mat;
    Eigen::Matrix4f rotate_mat;
    Eigen::Matrix4f transform_mat;

    Eigen::Vector3f coord_scale_vec;
};

} // namespace Vernon

#endif
