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

class Scene {
public:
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
    // object related functions
    ObjectId addObject(const std::shared_ptr<Geometry::Object> &object);
    std::optional<ObjectId> getObjectId(const std::string &name) {
        if (obj_name_to_index.find(name) != obj_name_to_index.end()) {
            return obj_name_to_index[name];
        }
        return std::nullopt;
    }
    std::optional<std::string> getObjectName(ObjectId id) {
        if (singleton_object.hasItem(id)) {
            return singleton_object.getItem(id)->name();
        }
        return std::nullopt;
    }
    std::shared_ptr<Geometry::Object> getObjectById(ObjectId id) {
        if (singleton_object.hasItem(id))
            return singleton_object.getItem(id);
        return nullptr;
    }
    std::shared_ptr<Geometry::Object> getObjectByName(const std::string &name) {
        if (obj_name_to_index.count(name))
            return getObjectById(obj_name_to_index[name]);
        return nullptr;
    }
    Render::RenderContext *renderContext() { return &render_context; }

    Utils::Container<std::shared_ptr<Geometry::Object>> &getObjects() { return singleton_object; }
    void removeObjectById(ObjectId object_id);
    void removeObjectByName(const std::string &name);
    // group related functions
    int packToGroup(std::unordered_set<int> &object_id_set);
    void unpackGroup(int group_id);
    void deleteGroup(int group_id);
    void packIntoGroup(std::shared_ptr<Geometry::Object> &group, int object_id);
    void unPackFromGroup(std::shared_ptr<Geometry::Object> &group, int object_id);
    std::pair<Utils::Framef, bool> getObjectGroupFrame(int group_id);
    std::pair<Utils::Framef, bool> getObjectFrame(int obj_id);

    void objectUpdate();
    int loadObject(const std::string &objPath, objectType type = POLY_MESH);
    void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) { animation = std::move(anim); }
    void animationStart() { animation_init = true; }
    void animationPlay(float ts);
    // std::unordered_set<int> &getSelectedGroup() { return selected_groups; }
    std::unordered_set<int> getObjectInGroup(int group_id);

    // std::unordered_map<int, std::shared_ptr<Geometry::Object>> &getObjectGroup() { return group_object; }
    Utils::Container<std::shared_ptr<Geometry::Object>> &getObjectGroup() { return group_object; }
    Geometry::BoundBox3f getBoundBox() { return bvh.getRootBoundBox(); }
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
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Geometry::Object *obj) {
        return light_transport_coeff[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff; }
    /// \brief generate LOD for current scene
    void genLOD(int level);
    void initMotion(float fps);
    void resetMotion();
    void updateMotion();
    template <typename IntersectionType> void rayIntersect(const Geometry::Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Geometry::Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        bvh.rayIntersect(ray, intersection);
    }
    template <typename RelationType>
    void regionSelect(Geometry::ViewField &region, RelationType &relations,
                      std::function<bool(Geometry::SurfaceRelationType)> filter) {
        static_assert(std::is_base_of_v<Geometry::SurfaceRelation, RelationType>,
                      "RelationType should be derived from SurfaceRelation");
        bvh.regionSelect(region, relations, filter);
    }
    void faceCulling(const Geometry::ViewField &region);
    int getGroupID(int obj_id) {
        if (object_to_group.find(obj_id) != object_to_group.end())
            return object_to_group[obj_id];
        return -1;
    }
    int getGroupID(const std::string &obj_name) {
        if (obj_name_to_index.find(obj_name) != obj_name_to_index.end()) {
            int obj_id = obj_name_to_index[obj_name];
            return getGroupID(obj_id);
        }
        return -1;
    }
    /// \brief rebuild bvh when object update
    void bvhRebuild();
    /// \brief get objects whose parent is null, mainly for traversing objects
    std::vector<std::shared_ptr<Geometry::Object>> rootObjects();

    void getRegionSelectFaces(const Geometry::ViewField &region,
                              std::unordered_map<int, std::unordered_set<int>> &faces);
    void dumpScreenPixels(int width, int height, GLenum format, void *pixels);

    const std::unordered_map<std::string, std::unordered_set<int>> &queryCullingFaces() const { return culling_faces; }

    /// \brief build render pass into render graph
    template <typename RenderPassType, typename... Args>
    std::shared_ptr<RenderPassType> buildRenderPass(Args &&...args) {
        return render_graph.buildPass<RenderPassType>(std::forward<Args>(args)...);
    }
    /// \brief build dependency of render pass to determine sequence
    void addDependency(const std::shared_ptr<Render::RenderPass> &depender,
                       const std::shared_ptr<Render::RenderPass> &dependee) {
        render_graph.addDependency(depender, dependee);
    }
    /// \brief scene will store the surfacemesh pass
    std::shared_ptr<Render::SurfaceMeshPass> meshPass() const { return mesh_pass; }

    ~Scene();
    std::unique_ptr<SkinAnimation> animation;

private:
    std::string _name;

    Render::FrameBuffer _framebuffer;
    Render::RenderGraph render_graph;
    Render::RenderContext render_context;
    std::shared_ptr<Render::SurfaceMeshPass> mesh_pass;
    // objects
    std::unordered_map<std::string, ObjectId> obj_name_to_index;
    Utils::Container<std::shared_ptr<Geometry::Object>> singleton_object;
    // std::unordered_map<ObjectId, std::shared_ptr<Geometry::Object>> singleton_object;
    // std::unordered_map<std::shared_ptr<Geometry::Object>, int> object_to_index;
    // std::unordered_set<int> current_object_ids;
    // objects group
    std::unordered_map<std::string, int> group_name_to_index;
    // std::unordered_map<int, PrimitiveGroup *> object_group;
    // std::unordered_map<int, std::shared_ptr<Geometry::Object>> group_object;
    Utils::Container<std::shared_ptr<Geometry::Object>> group_object;
    std::unordered_map<ObjectId, ObjectGroupId> object_to_group;
    // selected objects set
    Utils::IDManager group_id_manager;
    // std::unordered_set<int> current_group_ids;
    // terrain
    std::unique_ptr<Terrain> terrain;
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
    std::unordered_map<Geometry::Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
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
