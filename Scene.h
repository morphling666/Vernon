#ifndef SCENE_H
#define SCENE_H

#include "animation/animation.h"
#include "env.h"
#include "geometry/coordinate.h"
#include "geometry/cube.h"
#include "geometry/plane.h"
#include "geometry/primitive.h"
#include "geometry/sphere.h"
#include "geometry/voronoi/delaunay3D.h"
#include "physics_engine/motion.h"
#include "procedual_generator/terrain.h"
#include "render/Shader.h"
#include "render/camera.h"
#include "render/light/light.h"
#include "render/material/pbr_precompute.h"
#include "render/prt.h"
#include "render/render_graph.h"
#include "render/texture.h"
#include "robotics/robot.h"
#include "stroke/stroke.h"

#include "reflection/serialization.h"
#include "utils/vernon_test.h"

class MainEditorViewer;

namespace Vernon {

enum objectType { POLY_MESH, POINTS_CLOUD, CURVE };
enum Direction { FORWARD, BACKWARD, LEFT, RIGHT, UP, DOWN };
enum RenderView { EDIT_VIEW, GAME_VIEW };

class Scene {
public:
    Scene(QOpenGLWidget *window = nullptr) {
        current_window = window;
        renderMode = ENABLE_FACE;
        enableGlobalIllumination = false;
        active_camera = nullptr;
    }
    void setName(std::string name) { scene_name = name; }
    inline int width() { return current_window->width(); }
    inline int height() { return current_window->height(); }
    QOpenGLWidget *getWindow() { return current_window; }
    // save scene
    void serialize(BinarySerializer &s);
    // restore scene
    void deserialize(BinaryDeserializer &s);
    // object related functions
    int allocateObjectID();
    void AddObject(const std::shared_ptr<Geometry::Object> &obj);
    void deleteObject(std::shared_ptr<Geometry::Object> &obj);
    // group related functions
    int allocateGroupID();
    int packToGroup(std::unordered_set<int> &obj_ids);
    void unpackGroup(int group_id);
    void deleteGroup(int group_id);
    void packIntoGroup(std::shared_ptr<PrimitiveGroup> &group, std::shared_ptr<Geometry::Object> &obj);
    void unPackFromGroup(std::shared_ptr<PrimitiveGroup> &group, std::shared_ptr<Geometry::Object> &obj);
    std::pair<Utils::Transform, bool> getObjectGroupTransform(int group_id);
    std::pair<Utils::Transform, bool> getObjectTransform(int obj_id);

    void objectUpdate();
    int loadObject(const std::string &objPath, objectType type = POLY_MESH);
    void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) { animation = std::move(anim); }
    void animationStart() { animation_init = true; }
    void animationPlay(float ts);
    // std::unordered_set<int> &getSelectedGroup() { return selected_groups; }
    std::unordered_set<int> getObjectInGroup(int group_id) {
        std::unordered_set<int> obj_ids;
        for (auto &child : object_group[group_id]->children()) {
            obj_ids.insert(obj_name_to_index[child.first]);
        }
        return obj_ids;
    }
    std::shared_ptr<Geometry::Object> &getObject(int obj_id) { return objects[obj_id]; }
    std::unordered_map<int, std::shared_ptr<Geometry::Object>> &getObjects() { return objects; }
    std::unordered_map<int, std::shared_ptr<Render::ObjectRenderPass>> &getObjectsRenderPass() {
        return objects_render_pass;
    }
    std::unordered_map<int, std::shared_ptr<PrimitiveGroup>> &getObjectGroup() { return object_group; }
    Utils::BoundBox3f getBoundBox() { return bvh.getRootBoundBox(); }
    // light related functions
    void AddLight(std::unique_ptr<Light> &&l, const std::string &name = "") {
        int light_num = lights.size();
        int light_id = light_num;
        for (int i = 0; i < light_num; ++i) {
            if (lights.find(i) == lights.end()) {
                light_id = i;
                break;
            }
        }
        std::string light_name = name;
        if (!name.size())
            light_name = "Light_" + std::to_string(light_id);
        if (light_name_to_id.find(light_name) == light_name_to_id.end()) {
            light_name_to_id[light_name] = light_id;
            lights[light_id] = std::forward<std::unique_ptr<Light>>(l);
        } else {
            throw std::string("Light name is duplicated");
        }
        // lights.emplace_back(std::forward<std::unique_ptr<Light>>(l));
    }
    // camera related functions
    void addCamera(std::unique_ptr<Camera> &&camera, const std::string &name = "");
    void setActiveCamera(const std::string &name) {
        if (camera_name_to_id.find(name) != camera_name_to_id.end()) {
            int camera_id = camera_name_to_id[name];
            active_camera = cameras[camera_id].get();
        } else {
            throw std::string("Camera name is not found");
        }
    }
    void removeAllCamera() {
        cameras.clear();
        camera_name_to_id.clear();
        active_camera = nullptr;
    }
    void removeAllLight() {
        lights.clear();
        light_name_to_id.clear();
    }
    void clearRenderGraph() { render_graph.clear(); }
    void setCurrentWindow(QOpenGLWidget *widget);
    void render();
    void setRenderMode(int mode);
    inline int getRenderMode() { return renderMode; }
    void setRenderOption(bool enable_GI) { enableGlobalIllumination = enable_GI; }
    void initScene();

    inline Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &proj_vec) {
        return active_camera->NDCSpaceToWorldSpace(proj_vec);
    }
    inline Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_vec) {
        return active_camera->worldSpaceToNDCSpace(world_vec);
    }
    std::unordered_map<int, std::unique_ptr<Light>> &getLight() { return lights; }

    Camera *getCamera() { return active_camera; }
    Camera *getCamera(const std::string &name) { return cameras[camera_name_to_id[name]].get(); }
    Eigen::Vector3f getCurrentCursorPos() { return Eigen::Vector3f::Zero(); }
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Geometry::Object *obj) {
        return light_transport_coeff[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff; }
    void get_uv();
    void genLOD(int level);
    void initMotion(float fps);
    void resetMotion();
    void updateMotion();
    template <typename IntersectionType> void rayIntersect(const Utils::Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Utils::Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        bvh.rayIntersect(ray, intersection);
    }
    template <typename RelationType>
    void regionSelect(ViewField &region, RelationType &relations, std::function<bool(SurfaceRelationType)> filter) {
        static_assert(std::is_base_of_v<SurfaceRelation, RelationType>,
                      "RelationType should be derived from SurfaceRelation");
        bvh.regionSelect(region, relations, filter);
    }
    void faceCulling(const ViewField &region);
    inline int getGroupID(int obj_id) {
        if (object_to_group.find(obj_id) != object_to_group.end())
            return object_to_group[obj_id];
        return -1;
    }
    inline int getGroupID(const std::string &obj_name) {
        if (obj_name_to_index.find(obj_name) != obj_name_to_index.end()) {
            int obj_id = obj_name_to_index[obj_name];
            return getGroupID(obj_id);
        }
        return -1;
    }
    inline int getObjectID(const std::string &obj_name) {
        if (obj_name_to_index.find(obj_name) != obj_name_to_index.end()) {
            return obj_name_to_index[obj_name];
        }
        return -1;
    }
    void bvhRebuild();
    void getRegionSelectFaces(const ViewField &region, std::unordered_map<int, std::unordered_set<int>> &faces);
    void dumpScreenPixels(int width, int height, GLenum format, void *pixels);
    ~Scene();
    std::unique_ptr<SkinAnimation> animation;
    Render::RenderGraph render_graph;
    Utils::TransformTreeSystem<Primitive> system;
    // robot
    std::unique_ptr<Robotics::Robot> robot;

private:
    int renderMode;
    bool enableGlobalIllumination;

    QOpenGLWidget *current_window;
    // objects
    std::unordered_map<std::string, int> obj_name_to_index;
    std::unordered_map<int, std::shared_ptr<Geometry::Object>> objects;
    std::unordered_map<int, std::shared_ptr<Render::ObjectRenderPass>> objects_render_pass;
    std::unordered_map<std::shared_ptr<Geometry::Object>, int> object_to_index;
    std::unordered_set<int> current_object_ids;
    // objects group
    std::unordered_map<std::string, int> group_name_to_index;
    // std::unordered_map<int, PrimitiveGroup *> object_group;
    std::unordered_map<int, std::shared_ptr<PrimitiveGroup>> object_group;
    std::unordered_map<int, int> object_to_group;
    // selected objects set
    std::unordered_set<int> current_group_ids;
    // terrain
    std::unique_ptr<Terrain> terrain;
    // tetra
    std::unique_ptr<Geometry::Delaunay::Delaunay3D> tetra;
    std::string scene_name;
    // <id, camera>
    std::unordered_map<int, std::unique_ptr<Camera>> cameras;
    // <name, id>
    std::unordered_map<std::string, int> camera_name_to_id;
    Camera *active_camera;
    // <id, light>
    std::unordered_map<int, std::unique_ptr<Light>> lights;
    // <name, id>
    std::unordered_map<std::string, int> light_name_to_id;

    PhysicsEngine::Motion motion;
    bool animation_init = false;

    // BVHTree<Object> bvh;
    Utils::BVHTree bvh;

    std::vector<float> light_coeff;
    std::unordered_map<Geometry::Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
};

struct BRDF {
    void setScene(Scene *s);
    float computeDiffuse(Eigen::Vector3f &normal, Utils::Ray3f &ray);
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, Utils::Ray3f &ray);
    Scene *scene;
};

} // namespace Vernon

#endif
