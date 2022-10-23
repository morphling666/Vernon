#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "utils/boundbox.h"
#include "mesh/gbuffer.h"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include "types/types.h"
#include "render/material/material.h"
#include "physical_engine/physical_element.h"
//#include "coordinate.h"

#define ENABLE_COORD    0x00000001
#define ENABLE_FACE     0x00000002
#define ENABLE_EDGE     0x00000004
#define ENABLE_NORMAL   0x00000008
#define ENABLE_VERTEX   0x00000010
#define ENABLE_GEODESIC 0x00000020


namespace Vernon {

class Scene;

enum ObjectTrait { TRIANGLE_MESH, POLYGON_MESH, VOXEL_MESH };

enum SubdivisionType { LOOP_SUBDIVISION, CATNULLCLARK_SUBDIVISION };

enum CoordinateMode { MOVE_MODE, SCALE_MODE, ROTATE_MODE };

class PolygonMesh;
class Cube;

struct Coordinate {
    Coordinate();
    Coordinate(const Coordinate &cd);
    Coordinate &operator=(const Coordinate &cd);
    void render();
    void hitWhichObject(const Ray &ray);
//    std::unique_ptr<Cube> cube_center;
//    // scale_coord object
//    std::unique_ptr<Cube> cube_x;
//    std::unique_ptr<Cube> cube_y;
//    std::unique_ptr<Cube> cube_z;
//    std::unique_ptr<Cube> scale_x;
//    std::unique_ptr<Cube> scale_y;
//    std::unique_ptr<Cube> scale_z;
//    // move_coord object
//    std::unique_ptr<PolygonMesh> move_x;
//    std::unique_ptr<PolygonMesh> move_y;
//    std::unique_ptr<PolygonMesh> move_z;
//    // rotate_coord object
//    std::unique_ptr<PolygonMesh> rotate_x;
//    std::unique_ptr<PolygonMesh> rotate_y;
//    std::unique_ptr<PolygonMesh> rotate_z;
    CoordinateMode mode;
    // world coordinate
    Eigen::Vector3f origin;
};

class Object {
public:
    Object();
    Object(const Object &obj);
    Object &operator=(const Object &obj);
    virtual void renderVertex();
    virtual void renderEdge();
    virtual void renderFace();
    virtual void renderNormal();
    virtual void renderCoordinates();
    virtual void renderGeodesic();
    virtual void renderSilhouette();
    void render(int renderMode);
    void setShadowMap(glm::mat4x4 &MVP, GLuint tex) {
        lightMVP = MVP;
        shadowMapTexture = tex;
    }
    void setGBuffer(GBuffer &buffer) { gBuffer = buffer; }
    void setRotationMatrix(glm::mat4x4 &rot) { rotation = rot; }
    void setScaleMatrix(glm::mat4x4 &scale_) { scale = scale_; }
    void setTranslationMatrix(glm::mat4x4 &trans) { translation = trans; }
    virtual void generateUV();
    virtual void smooth(int level, bool is_global);
    virtual void subdivision(SubdivisionType type, int level);
    virtual void generateLOD(int level);
    void addToScene(Scene *scene);
    virtual void applyMaterial(const std::shared_ptr<Material> &material);
    virtual void resetMaterial();
    virtual void applyPhysicalTrait(const std::shared_ptr<PhysicalElement> &pe);
    virtual void resetPhysicalTrait();
    virtual Intersection rayIntersect(Ray &ray) { return Intersection(); }
    virtual BoundBox &getBoundBox() { return topBoundBox; }
    glm::mat4 &getModel() { return model; }
    glm::mat4 &getScale() { return scale; }
    glm::mat4 &getRotation() { return rotation; }
    glm::mat4 &getTranslation() { return translation; }
    Eigen::Vector3f getCentriod() { return coord.origin; }
    bool is_colidable() { return colidable; }
    bool is_freezed() { return freeze; }
    void change_status(bool colide, bool frez) {
        colidable = colide;
        freeze = frez;
    }
    virtual ~Object() {}
    ObjectTrait trait;

protected:
    bool hasSelected = false;
    Scene *viewers;
    Coordinate coord;
    BoundBox topBoundBox;
    glm::mat4x4 lightMVP;
    GLuint shadowMapTexture;
    GBuffer gBuffer;
    glm::mat4 model;
    glm::mat4 translation;
    glm::mat4 scale;
    glm::mat4 rotation;
    bool colidable = false;
    bool freeze = true;
};
}
#endif
