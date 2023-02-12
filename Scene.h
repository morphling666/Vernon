#ifndef SCENE_H
#define SCENE_H

#include "animation/animation.h"
#include "env.h"
#include "geometry/coordinate.h"
#include "geometry/cube.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "physical_engine/motion.h"
#include "procedual_generator/terrain.h"
#include "render/Shader.h"
#include "render/camera.h"
#include "render/light/light.h"
#include "render/material/pbr_precompute.h"
#include "render/prt.h"
#include "render/render.h"
#include "render/texture.h"
#include "stroke/stroke.h"
#include "utils/BVH.h"
#include "utils/spatial_hashing.h"
#include "utils/vernon_test.h"
#include <QMatrix4x4>
#include <QVector3D>
#include <vector>

class MainEditorViewer;

namespace Vernon {

enum objectType { POLY_MESH, POINTS_CLOUD, CURVE };
enum Direction { FORWARD, BACKWARD, LEFT, RIGHT, UP, DOWN };
enum RenderView { EDIT_VIEW, GAME_VIEW };

class Scene {
public:
    Scene() {
        current_window = nullptr;
        renderMode = ENABLE_FACE;
        enableGlobalIllumination = false;
        active_camera = NULL;
    }
    Scene(int scr_width, int scr_height) {
        current_window = nullptr;
        renderMode = ENABLE_FACE;
        enableGlobalIllumination = false;
        screenWidth = scr_width;
        screenHeight = scr_height;
        active_camera = NULL;
    }
    void setName(std::string name) { scene_name = name; }
    // object related functions
    int allocateObjectID();
    void AddObject(const std::shared_ptr<Object> &obj);
    void deleteObject(std::shared_ptr<Object> &obj);
    // group related functions
    int allocateGroupID();
    void packSelectedToGroup();
    void unpackSelectedGroup();
    int packToGroup(std::unordered_set<int> &obj_ids);
    void unpackGroup(int group_id);
    void deleteSelectedGroup();
    void deleteGroup(int group_id);
    void deleteGroupObject(int obj_id);
    // interacte with ibject
    void hitObject(QPointF &pos, bool keep = false);

    void objectUpdate();
    VernonResult loadObject(const std::string &objPath, objectType type = POLY_MESH);
    void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) { animation = std::move(anim); }
    void animationStart() { animation_init = true; }
    void animationPlay(float ts);
    std::unordered_set<int> &getSelectedGroup() { return selected_groups; }
    std::unordered_set<int> &getObjectInGroup(int group_id) { return group_to_object[group_id]; }
    std::shared_ptr<Object> &getObject(int obj_id) { return objects[obj_id]; }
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
    void updateCursorMove(QPointF &cur_pos, QPointF &prev_pos);
    void recordCursorPos(const QPointF &cur_pos);
    void releaseCursor();
    void switchCoordinateComponent(CoordinateMode mode);
    void strokeTerminate();
    void strokeSampling(QPointF &cur_pos, QPointF &prev_pos);
    // catch cursor position
    void cursorMoveCatch(QPointF &cur_pos, QPointF &prev_pos);
    void cameraMove(Direction dir);
    void updateWheelMove(QPointF &delta);
    // void setCurrentWindow(MyOpenGLWidget *widget);
    void setCurrentWindow(QOpenGLWidget *widget);
    void render_default();
    void renderEnvironment();
    void render();
    void setRenderMode(int mode);
    void setRenderOption(bool enable_GI) { enableGlobalIllumination = enable_GI; }
    void renderEditView();
    void renderGameView();
    void enterEditMode() { render_view = EDIT_VIEW; }
    void enterGameMode() { render_view = GAME_VIEW; }
    void initScene();
    void initEditView();

    Eigen::Vector3f projectionSpaceToWorldSpace(const Eigen::Vector3f &proj_vec);
    Eigen::Vector3f worldSpaceToProjectionSpace(const Eigen::Vector3f &world_vec);
    //    glm::mat4 &getProjection() { return active_camera->projection; }
    //    glm::mat4 &getModel() { return active_camera->model; }
    //    glm::mat4 &getView() { return active_camera->view; }
    glm::mat4 &getProjection() {
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                projection[i][j] = active_camera->projection(j, i);
            }
        }
        return projection;
    }
    glm::mat4 &getModel() {
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                model[i][j] = active_camera->model(j, i);
            }
        }
        return model;
    }
    glm::mat4 &getView() {
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                view[i][j] = active_camera->view(j, i);
            }
        }
        return view;
    }
    std::unordered_map<int, std::unique_ptr<Light>> &getLight() { return lights; }
    int getScreenWidth() { return screenWidth; }
    int getScreenHeigth() { return screenHeight; }
    Camera *getCamera() { return active_camera; }
    Eigen::Vector3f getCurrentCursorPos() { return Eigen::Vector3f::Zero(); }
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Object *obj) {
        return light_transport_coeff[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff; }
    void get_uv();
    void smooth(int level, bool is_global);
    void subdivision(int level);
    void genLOD(int level);
    void initMotion(float fps);
    void resetMotion();
    void updateMotion();
    void applyMaterial();
    void resetMaterial();
    void applyPhysicalTrait();
    void resetPhysicalTrait();
    Intersection rayIntersect(Ray &ray);
    void bvhRebuild();
    void RayTracing() {}
    void activeStroke(StrokeType type);
    void dumpScreenPixels(int width, int height, GLenum format, void *pixels);
    ~Scene();
    std::unique_ptr<SkinAnimation> animation;
    Transform transform;

private:
    int renderMode;
    RenderView render_view = GAME_VIEW;
    bool enableGlobalIllumination;
    // MyOpenGLWidget *current_window;
    QOpenGLWidget *current_window;
    std::unordered_map<int, std::shared_ptr<Object>> objects;
    std::unordered_map<std::shared_ptr<Object>, int> object_to_index;
    std::unordered_set<int> current_object_ids;
    std::unordered_map<int, int> object_to_group;
    std::unordered_map<int, std::unordered_set<int>> group_to_object;
    std::unordered_map<int, std::unique_ptr<CoordinateComponentor>> group_to_coord;
    // selected objects set
    std::unordered_set<int> selected_groups;
    std::unordered_set<int> current_group_ids;

    std::unique_ptr<CoordinateComponentor> tmp_coord_component;
    bool display_coord = false;
    // stroke
    std::unique_ptr<Stroke> active_stroke;
    // terrain
    std::unique_ptr<Terrain> terrain;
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

    Motion motion;
    // std::unique_ptr<SkinAnimation> animation;
    bool animation_init = false;

    BVHTree<Object> bvh;
    SpatialHashing3D obj_hash;
    RenderGraph edit_graph;
    RenderGraph game_graph;
    Shader sceneShader;
    Shader envShader;
    Shader shadowShader;
    Shader gbufferShader;
    GLuint envTextureId;
    std::pair<int, int> env_wh;
    std::vector<Eigen::Vector3f> env_pixels;
    PrecomputedRadianceTransfer prt;
    std::vector<float> light_coeff;
    std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
    // std::vector<Light> lights;
    // std::vector<std::unique_ptr<Light>> lights;
    glm::mat4 projection;
    glm::mat4 model;
    glm::mat4 view;

    int screenWidth;
    int screenHeight;
    GLfloat skyboxVertices[108] = {
        // posx
        1.0f, -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, -1.0f, 1.0f, -1.0f,
        -1.0f,
        // negx
        -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f,
        -1.0f, 1.0f,
        // posy
        -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f,
        -1.0f,
        // negy
        -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, 1.0f,
        -1.0f, 1.0f,
        // posz
        -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, -1.0f, 1.0f, -1.0f, -1.0f,
        1.0f,
        // negz
        -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
        -1.0f};
};

struct BRDF {
    void setScene(Scene *s);
    float computeDiffuse(Eigen::Vector3f &normal, Ray &ray);
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, Ray &ray);
    Scene *scene;
};

} // namespace Vernon

#endif
