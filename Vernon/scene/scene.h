#ifndef SCENE_H
#define SCENE_H

#include "animation/animation.h"
#include "geometry/voronoi/delaunay3D.h"
#include "procedual_generator/terrain.h"
#include "render/camera.h"
#include "render/light/light.h"
#include "render/pass/mesh_pass.h"
#include "utils/container.h"
// #include "stroke/stroke.h"

#include "reflection/serialization.h"

namespace Vernon {

enum objectType { POLY_MESH, POINTS_CLOUD, CURVE };
enum Direction { FORWARD, BACKWARD, LEFT, RIGHT, UP, DOWN };
enum RenderView { EDIT_VIEW, GAME_VIEW };

using ObjectId = size_t;
using ObjectGroupId = size_t;
using LightId = size_t;
using CameraId = size_t;

class Scene : public Utils::EventBundle {
public:
    // event list
    struct AddObject {
        Object *obj{nullptr};
    };
    struct RemoveObject {
        Object *obj{nullptr};
    };

    Scene(const std::string &name = "");
    const std::string &name() const { return _name; }
    int width() const;
    int height() const;
    const Render::FrameBuffer &framebuffer() const { return _framebuffer; }
    void resize(int width, int height);
    // save scene
    void serialize(BinarySerializer &s);
    // restore scene
    void deserialize(BinaryDeserializer &s);
    /// \brief add object which will be auto managed and rendered
    void addObject(const std::shared_ptr<Object> &object, bool auto_tune = true);
    /// \brief get object id
    std::optional<ObjectId> getObjectId(const Object *object) const;
    /// \brief remove object
    void removeObject(Object *object, bool auto_tune = true);
    /// \brief get all the objects in the scene
    const std::vector<std::shared_ptr<Object>> &getObjects() const;
    /// \brief get root objects which do not have parent in the scene
    std::vector<std::shared_ptr<Object>> getRootObjects() const;

    /// \brief add object group which will be auto managed and rendered
    void addObjectGroup(const std::shared_ptr<ObjectGroup> &object_group);
    /// \brief remove object group
    void removeObjectGroup(ObjectGroup *object_group);
    /// \brief pack objects into an existed group
    ObjectGroup *packToGroup(const std::vector<std::shared_ptr<Object>> &objects, std::string group_name = "");
    /// \brief get all the object groups in the scene
    const std::vector<std::shared_ptr<ObjectGroup>> &getObjectGroups() const;

    Render::RenderContext *renderContext() { return &render_context; }

    int loadObject(const std::string &objPath, objectType type = POLY_MESH);
    void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) { animation = std::move(anim); }
    void animationStart() { animation_init = true; }
    void animationPlay(float ts);

    Geometry::AxisAlignedBound3f getBoundBox() const;
    // light related functions
    /// \brief add light to scene, if name is not set, name will be set to Light {id}
    /// \param light: light to add which can be directinal, point, spot light
    /// \return allocated light id
    LightId addLight(const std::shared_ptr<Light> &light);
    std::shared_ptr<Light> &getLight(LightId id) { return lights.getItem(id); }
    Utils::Container<std::shared_ptr<Light>> &getLights() { return lights; }
    void removeLightById(LightId id);
    void removeLightByName(const std::string &name);
    void removeAllLight() {
        lights.clear();
        light_name_to_id.clear();
    }

    // camera related functions
    /// \brief add camera to scene, if name is not set, name will be set to Camera {id}
    /// \param camera: camera to add which can be perspective, orth camera
    /// \return allocated camera id
    CameraId addCamera(const std::shared_ptr<Camera> &camera);
    std::shared_ptr<Camera> &getCamera(CameraId id) { return cameras.getItem(id); }
    Utils::Container<std::shared_ptr<Camera>> &getCameras() { return cameras; }
    /// \brief active camera for rendering which used id
    void activeCameraById(CameraId id);
    /// \brief active camera for rendering which used name
    void activeCameraByName(const std::string &name);
    /// \brief return active camera
    std::shared_ptr<Camera> &getActiveCamera() { return active_camera; }

    void removeCamerById(CameraId id);
    void removeCamerByName(const std::string &name);
    void removeAllCamera() {
        cameras.clear();
        camera_name_to_id.clear();
        active_camera = nullptr;
    }

    void render();
    /// \brief setup scene resources
    void initScene();

    Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &proj_vec) {
        return active_camera->NDCSpaceToWorldSpace(proj_vec);
    }
    Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_vec) {
        return active_camera->worldSpaceToNDCSpace(world_vec);
    }

    Eigen::Vector3f getCurrentCursorPos() { return Eigen::Vector3f::Zero(); }
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Object *obj) {
        return light_transport_coeff[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff; }
    /// \brief generate LOD for current scene
    void genLOD(int level);
    void initMotion(float fps);
    void resetMotion();
    void updateMotion();
    template <typename IntersectionType> void rayIntersect(const Geometry::Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Geometry::RayIntersectionf, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        bvh.rayIntersect(ray, intersection);
    }
    template <typename RelationType>
    void regionSelect(Geometry::Frustum3f &region, Geometry::ShapeRelationResult &relations,
                      std::function<bool(Geometry::ShapeRelation)> filter) {
        static_assert(std::is_base_of_v<Geometry::ShapeRelationResult, RelationType>,
                      "RelationType should be derived from SurfaceRelation");
        bvh.regionSelect(region, relations, filter);
    }
    void faceCulling(const Geometry::Frustum3f &region);

    /// \brief rebuild bvh when object update
    void bvhRebuild();

    void getRegionSelectFaces(const Geometry::Frustum3f &region,
                              std::unordered_map<int, std::unordered_set<int>> &faces);
    void dumpScreenPixels(int width, int height, GLenum format, void *pixels);

    const std::unordered_map<std::string, std::unordered_set<int>> &queryCullingFaces() const { return culling_faces; }

    /// \brief build render pass into render graph
    template <typename RenderPassType, typename... Args> RenderPassType *buildRenderPass(Args &&...args) {
        return render_graph.buildPass<RenderPassType>(std::forward<Args>(args)...);
    }
    /// \brief build dependency of render pass to determine sequence
    void addDependency(Render::RenderPass *depender, Render::RenderPass *dependee) {
        render_graph.addDependency(depender, dependee);
    }
    /// \brief scene will store the surfacemesh pass
    std::shared_ptr<Render::SurfaceMeshPass> meshPass() const { return mesh_pass; }
    Render::MeshManager *meshManager() { return mesh_manager.get(); }
    ~Scene();
    std::unique_ptr<SkinAnimation> animation;

private:
    /// \brief rebuild bvh and adjust camera parameter
    void autoTune();

    struct Index {
        size_t offset;
        size_t id;
    };
    std::string _name;

    Render::FrameBuffer _framebuffer;
    Render::RenderGraph render_graph;
    Render::RenderContext render_context;
    std::shared_ptr<Render::SurfaceMeshPass> mesh_pass;
    std::unique_ptr<Render::MeshManager> mesh_manager;
    // objects
    std::vector<std::shared_ptr<Object>> _objects;
    std::unordered_map<const Object *, Index> object_to_index;
    IDManager object_id_manager;

    // objects group
    std::vector<std::shared_ptr<ObjectGroup>> _object_groups;
    std::unordered_map<const ObjectGroup *, Index> object_group_to_index;
    IDManager object_group_id_manager;

    // tetra
    std::unique_ptr<Geometry::Delaunay::Delaunay3D> tetra;
    // <id, camera>
    Utils::Container<std::shared_ptr<Camera>> cameras;
    // <name, id>
    std::unordered_map<std::string, CameraId> camera_name_to_id;

    std::shared_ptr<Camera> active_camera;
    // <id, light>
    Utils::Container<std::shared_ptr<Light>> lights;
    // std::unordered_map<int, std::unique_ptr<Light>> lights;
    // <name, id>
    std::unordered_map<std::string, LightId> light_name_to_id;

    bool animation_init = false;

    Utils::BVHTree bvh;

    std::vector<float> light_coeff;
    std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
    std::unordered_map<std::string, std::unordered_set<int>> culling_faces;
};

struct BRDF {
    void setScene(Scene *s);
    float computeDiffuse(Eigen::Vector3f &normal, Geometry::Ray3f &ray);
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, Geometry::Ray3f &ray);
    Scene *scene;
};

} // namespace Vernon

#endif
