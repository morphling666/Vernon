#ifndef COORDINATE_H
#define COORDINATE_H

#include "cube.h"
#include "mesh/polygon_mesh.h"
#include "object.h"

namespace Vernon {
namespace Geometry {

struct CoordinateTrait {
public:
    CoordinateTrait();
    void setColor(const Eigen::Vector3f &rgb);

protected:
    void customedRenderFace(Scene *scene, PolygonMesh *mesh);
    Eigen::Vector3f color;
    Render::Shader coord_shader;
};
class CoordinateMover : public PolygonMesh, public CoordinateTrait {
public:
    CoordinateMover();
};

class CoordinateRotator : public PolygonMesh, public CoordinateTrait {
public:
    CoordinateRotator();
};

class CoordinateScaler : public Cube, public CoordinateTrait {
public:
    CoordinateScaler();
    CoordinateScaler(float w, float h, float d);
    CoordinateScaler(const Eigen::Vector3f &size, const Eigen::Vector3f &origin = Eigen::Vector3f::Zero());
};

} // namespace Geometry

enum CoordinateActiveComponent { COMPONENT_NONE, COMPONENT_X, COMPONENT_Y, COMPONENT_Z, COMPONENT_CENTER };

class CoordinateComponentor {
public:
    CoordinateComponentor(Scene *sc = nullptr);
    void setTransform(const Utils::Transform &transform);
    Utils::Transform getTransform() {
        Utils::Transform transform;
        transform.origin = origin;
        transform.axis_x = coord_x;
        transform.axis_y = coord_y;
        transform.axis_z = coord_z;
        return transform;
    }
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
    Geometry::CoordinateScaler cube_center;
    // scale_coord object
    Geometry::CoordinateScaler cube_x;
    Geometry::CoordinateScaler cube_y;
    Geometry::CoordinateScaler cube_z;
    Geometry::CoordinateScaler scale_x;
    Geometry::CoordinateScaler scale_y;
    Geometry::CoordinateScaler scale_z;
    // move_coord object
    Geometry::CoordinateMover move_x;
    Geometry::CoordinateMover move_y;
    Geometry::CoordinateMover move_z;
    // rotate_coord object
    Geometry::CoordinateRotator rotate_x;
    Geometry::CoordinateRotator rotate_y;
    Geometry::CoordinateRotator rotate_z;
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
