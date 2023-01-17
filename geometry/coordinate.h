#ifndef COORDINATE_H
#define COORDINATE_H

#include "cube.h"
#include "mesh/polygon_mesh.h"

namespace Vernon {

class Coordinator : public PolygonMesh {
public:
    Coordinator();
    void setColor(const Eigen::Vector3f &rgb);
    void renderFace() override;

private:
    Eigen::Vector3f color;
};

class Rotator : public PolygonMesh {
public:
    Rotator();
    void setColor(const Eigen::Vector3f &rgb);
    void renderFace() override;

private:
    Eigen::Vector3f color;
};

enum CoordinateActiveComponent { COMPONENT_NONE, COMPONENT_X, COMPONENT_Y, COMPONENT_Z, COMPONENT_CENTER };

class CoordinateComponentor {
public:
    CoordinateComponentor();
    void updateOrigin(const Eigen::Vector3f &o, const BoundBox &box);
    void addToScene(Scene *sc);
    void render();
    void highlightHitComponent(Ray &ray);
    void resetStatus();
    void switchComponentMode(CoordinateMode mod) { mode = mod; }
    glm::mat4 updateMove(const Eigen::Vector2f &screen_offset);
    glm::mat4 updateScale(const Eigen::Vector2f &screen_offset);
    glm::mat4 updateRotate(const Eigen::Vector2f &screen_offset);
    glm::mat4 updatePosition(const Eigen::Vector2f &screen_offset);
    void updateActiveComponent(Ray &ray);
    Cube cube_center;
    // scale_coord object
    Cube cube_x;
    Cube cube_y;
    Cube cube_z;
    Cube scale_x;
    Cube scale_y;
    Cube scale_z;
    // move_coord object
    Coordinator move_x;
    Coordinator move_y;
    Coordinator move_z;
    // rotate_coord object
    Rotator rotate_x;
    Rotator rotate_y;
    Rotator rotate_z;
    CoordinateMode mode;
    // world coordinate
    Eigen::Vector3f origin;
    Eigen::Vector3f coord_x;
    Eigen::Vector3f coord_y;
    Eigen::Vector3f coord_z;
    Scene *scene = NULL;
    CoordinateActiveComponent active_component = COMPONENT_NONE;
    CoordinateActiveComponent hit_component = COMPONENT_NONE;

    glm::mat4 translate_mat;
    glm::mat4 scale_mat;
    glm::mat4 rotate_mat;
    glm::mat4 transform_mat;

    Eigen::Vector3f coord_scale_vec;
};

} // namespace Vernon

#endif
