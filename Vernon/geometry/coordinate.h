#ifndef COORDINATE_H
#define COORDINATE_H

#include "cube.h"
#include "render/shader.h"
#include "utils/transform.hpp"
#include "volume_mesh/polygon_mesh.h"

namespace vernon {

class Scene;
namespace geometry {

struct CoordinateTrait {
public:
    CoordinateTrait();
    void setColor(const Eigen::Vector3f &rgb);

protected:
    void customedRenderFace(Scene *scene, PolygonMesh *mesh);
    Eigen::Vector3f color;
    render::Shader coord_shader;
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

} // namespace geometry

enum CoordinateActiveComponent { COMPONENT_NONE, COMPONENT_X, COMPONENT_Y, COMPONENT_Z, COMPONENT_CENTER };

enum CoordinateMode { MOVE_MODE, SCALE_MODE, ROTATE_MODE };
class CoordinateComponentor {
public:
    CoordinateComponentor(Scene *sc = nullptr);
    void setFrame(const utils::Frame3f &frame, bool fixed);
    utils::Frame3f getFrame();
    void updateOrigin(const Eigen::Vector3f &o);
    void addToScene(Scene *sc);
    void render();
    void highlightHitComponent(geometry::Ray3f &ray);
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
    void updateActiveComponent(geometry::Ray3f &ray);
    geometry::CoordinateScaler cube_center;
    // scale_coord object
    geometry::CoordinateScaler cube_x;
    geometry::CoordinateScaler cube_y;
    geometry::CoordinateScaler cube_z;
    geometry::CoordinateScaler scale_x;
    geometry::CoordinateScaler scale_y;
    geometry::CoordinateScaler scale_z;
    // move_coord object
    geometry::CoordinateMover move_x;
    geometry::CoordinateMover move_y;
    geometry::CoordinateMover move_z;
    // rotate_coord object
    geometry::CoordinateRotator rotate_x;
    geometry::CoordinateRotator rotate_y;
    geometry::CoordinateRotator rotate_z;
    CoordinateMode mode;
    // world coordinate
    utils::Frame3f ref_frame;
    Eigen::Vector3f origin;
    Eigen::Vector3f coord_x;
    Eigen::Vector3f coord_y;
    Eigen::Vector3f coord_z;
    bool is_fixed;

    Scene *scene = NULL;
    CoordinateActiveComponent active_component = COMPONENT_NONE;
    CoordinateActiveComponent hit_component = COMPONENT_NONE;

    Eigen::Vector3f coord_scale_vec;
};

} // namespace vernon

#endif
