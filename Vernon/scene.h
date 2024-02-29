#ifndef SCENE_H
#define SCENE_H

#include "animation/animation.h"
#include "geometry/voronoi/delaunay3D.h"
#include "procedual_generator/terrain.h"
#include "render/camera.h"
#include "render/light/light.h"
// #include "render/material/pbr_precompute.h"
// #include "render/prt.h"
#include "render/render_graph.h"
#include "robotics/robot.h"
// #include "stroke/stroke.h"

#include "reflection/serialization.h"

namespace Vernon {

enum objectType { POLY_MESH, POINTS_CLOUD, CURVE };
enum Direction { FORWARD, BACKWARD, LEFT, RIGHT, UP, DOWN };
enum RenderView { EDIT_VIEW, GAME_VIEW };

class Scene {
public:
    Scene(VisualWindow *window = nullptr) {
        current_window = window;
        renderMode = ENABLE_FACE;
        enableGlobalIllumination = false;
        active_camera = nullptr;
    }
    std::string &name() { return scene_name; }
    const std::string &name() const { return scene_name; }
    int width() const;
    int height() const;
    VisualWindow *getWindow() { return current_window; }
    void setCurrentWindow(VisualWindow *window) { current_window = window; }
    // save scene
    void serialize(BinarySerializer &s);
    // restore scene
    void deserialize(BinaryDeserializer &s);
    // object related functions
    void addObject(const std::shared_ptr<Geometry::Object> &object);
    // void deleteObject(std::shared_ptr<Geometry::Object> &obj);
    void deleteObject(int object_id);
    // group related functions
    int packToGroup(std::unordered_set<int> &object_id_set);
    void unpackGroup(int group_id);
    void deleteGroup(int group_id);
    void packIntoGroup(std::shared_ptr<Geometry::Object> &group, int object_id);
    void unPackFromGroup(std::shared_ptr<Geometry::Object> &group, int object_id);
    std::pair<Utils::Transformf, bool> getObjectGroupTransform(int group_id);
    std::pair<Utils::Transformf, bool> getObjectTransform(int obj_id);

    void objectUpdate();
    int loadObject(const std::string &objPath, objectType type = POLY_MESH);
    void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) { animation = std::move(anim); }
    void animationStart() { animation_init = true; }
    void animationPlay(float ts);
    // std::unordered_set<int> &getSelectedGroup() { return selected_groups; }
    std::unordered_set<int> getObjectInGroup(int group_id);
    std::shared_ptr<Geometry::Object> &getObject(int obj_id) { return singleton_object[obj_id]; }
    std::unordered_map<int, std::shared_ptr<Geometry::Object>> &getObjects() { return singleton_object; }

    std::unordered_map<int, std::shared_ptr<Geometry::Object>> &getObjectGroup() { return group_object; }
    Geometry::BoundBox3f getBoundBox() { return bvh.getRootBoundBox(); }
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

    void render();
    void setRenderMode(int mode);
    int getRenderMode() { return renderMode; }
    void setRenderOption(bool enable_GI) { enableGlobalIllumination = enable_GI; }
    void initScene();

    Eigen::Vector3f NDCSpaceToWorldSpace(const Eigen::Vector3f &proj_vec) {
        return active_camera->NDCSpaceToWorldSpace(proj_vec);
    }
    Eigen::Vector3f worldSpaceToNDCSpace(const Eigen::Vector3f &world_vec) {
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
    int getObjectID(const std::string &obj_name) {
        if (obj_name_to_index.find(obj_name) != obj_name_to_index.end()) {
            return obj_name_to_index[obj_name];
        }
        return -1;
    }
    void bvhRebuild();
    void getRegionSelectFaces(const Geometry::ViewField &region,
                              std::unordered_map<int, std::unordered_set<int>> &faces);
    void dumpScreenPixels(int width, int height, GLenum format, void *pixels);
    void forEach(std::function<bool(const Geometry::Object &obj)> filter,
                 std::function<void(const Geometry::Object &obj)> func);
    ~Scene();
    std::unique_ptr<SkinAnimation> animation;
    Render::RenderGraph render_graph;
    // robot
    std::unique_ptr<Robotics::Robot> robot;

private:
    int renderMode;
    bool enableGlobalIllumination;

    VisualWindow *current_window;
    // objects
    std::unordered_map<std::string, int> obj_name_to_index;
    std::unordered_map<int, std::shared_ptr<Geometry::Object>> singleton_object;
    // std::unordered_map<std::shared_ptr<Geometry::Object>, int> object_to_index;
    Utils::IdentifierManager object_id_manager;
    // std::unordered_set<int> current_object_ids;
    // objects group
    std::unordered_map<std::string, int> group_name_to_index;
    // std::unordered_map<int, PrimitiveGroup *> object_group;
    std::unordered_map<int, std::shared_ptr<Geometry::Object>> group_object;
    std::unordered_map<int, int> object_to_group;
    // selected objects set
    Utils::IdentifierManager group_id_manager;
    // std::unordered_set<int> current_group_ids;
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

    bool animation_init = false;

    // BVHTree<Object> bvh;
    Utils::BVHTree bvh;
    Utils::TransformTree<float> hierarchy;

    std::vector<float> light_coeff;
    std::unordered_map<Geometry::Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
};

struct BRDF {
    void setScene(Scene *s);
    float computeDiffuse(Eigen::Vector3f &normal, Geometry::Ray3f &ray);
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, Geometry::Ray3f &ray);
    Scene *scene;
};

} // namespace Vernon

#endif
