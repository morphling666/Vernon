#ifndef COORDINATE_H
#define COORDINATE_H

#include "mesh/polygon_mesh.h"
#include "cube.h"

namespace Vernon {

class Coordinator: public PolygonMesh {
public:
    Coordinator();
    void setColor(const Eigen::Vector3f &rgb);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void renderFace() override;
private:
    Eigen::Vector3f color;
};

class Rotator: public PolygonMesh {
public:
    Rotator();
    void setColor(const Eigen::Vector3f &rgb);
    void rotate(float angle, const Eigen::Vector3f &axis);
    void renderFace() override;
private:
    Eigen::Vector3f color;
};

class CoordinateComponentor {
public:
    CoordinateComponentor();
    void rotate(float angle, const Eigen::Vector3f &axis);
    void translate(const Eigen::Vector3f &trans);
    void setOrigin(const Eigen::Vector3f &o);
    void addToScene(Scene *sc);
    void render();
    void hitWhichObject(const Ray &ray);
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
    Scene *scene = NULL;
};

}


#endif
