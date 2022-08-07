#ifndef SCENE_H
#define SCENE_H

#include "Shader.h"
#include "animation/animation.h"
#include "basic_shape/triangle.h"
#include "light/light.h"
#include "material/pbr_precompute.h"
#include "physical_engine/motion.h"
#include "procedual_generator/terrain.h"
#include "prt.h"
#include "stroke/stroke.h"
#include "texture.h"
#include "utils/BVH.h"
#include <QMatrix4x4>
#include <QVector3D>
#include <vector>

class MyOpenGLWidget;

enum objectType { POLY_MESH, POINTS_CLOUD, CURVE };
enum Direction { FORWARD, BACKWARD, LEFT, RIGHT, UP, DOWN };

struct Camera {
    Camera() { up = Eigen::Vector3f(0.0, 1.0, 0.0); }
    Camera(const Camera &camera) {
        position = camera.position;
        direction = camera.direction;
        up = camera.up;
        v = camera.v;
        u = camera.u;
    }
    Camera &operator=(Camera &camera) {
        position = camera.position;
        direction = camera.direction;
        up = camera.up;
        v = camera.v;
        u = camera.u;
        return *this;
    }
    glm::mat4 getRotateMatrix();
    glm::mat4 getTranslationMatrix();
    Eigen::Vector3f position;
    Eigen::Vector3f direction;
    Eigen::Vector3f up;
    Eigen::Vector3f v;
    Eigen::Vector3f u;
};

class Scene {
public:
    Scene() {
        current_window = nullptr;
        renderMode = FACES_MODE;
        enableGlobalIllumination = false;
        selected_objects = nullptr;
        model = glm::mat4x4(1.0);
        translation = glm::mat4x4(1.0);
        rotation = glm::mat4x4(1.0);
    }
    Scene(int scr_width, int scr_height) {
        current_window = nullptr;
        renderMode = FACES_MODE;
        enableGlobalIllumination = false;
        screenWidth = scr_width;
        screenHeight = scr_height;
        selected_objects = nullptr;
        model = glm::mat4x4(1.0);
        translation = glm::mat4x4(1.0);
        rotation = glm::mat4x4(1.0);
    }
    void setName(std::string name) { scene_name = name; }
    void loadGLTFScene(std::string &filename);
    void AddObject(Object *obj);
    void hitObject(QPointF &pos);
    void objectUpdate();
    void loadObject(std::string &objPath, objectType type = POLY_MESH);
    void loadGLTFAnimation(std::unique_ptr<SkinAnimation> &anim) {
        animation = std::move(anim);
    }
    void animationStart() { animation_init = true; }
    void deleteObject(Object *obj);
    Object *getSelectedObject() { return selected_objects; }
    void AddLight(std::unique_ptr<Light> &&l) {
        lights.emplace_back(std::move(l));
    }
    void updateCursorMove(QPointF &cur_pos, QPointF &prev_pos);
    void strokeSampleApply();
    void strokeSampleStart(QPointF &cur_pos, QPointF &prev_pos);
    void cameraMove(Direction dir, float move_rate = 0.1f);
    void updateWheelMove(QPointF &delta);
    void setCurrentWindow(MyOpenGLWidget *widget);
    void render_default();
    void renderEnvironment();
    void render();
    void setRenderMode(int mode);
    void setRenderOption(bool enable_GI) {
        enableGlobalIllumination = enable_GI;
    }
    void initScene();
    glm::mat4x4 &getProjection() { return projection; }
    glm::mat4x4 &getModel() { return model; }
    glm::mat4x4 &getView() { return view; }
    std::vector<std::unique_ptr<Light>> &getLight() { return lights; }
    int getScreenWidth() { return screenWidth; }
    int getScreenHeigth() { return screenHeight; }
    Camera &getCamera() { return camera; }
    std::vector<std::vector<float>> &getLightTransportCoeff(Mesh *mesh) {
        return light_transport_coeff[mesh];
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
    Intersection intersectionWithObject(Ray &ray);
    void RayTracing() {}
    ~Scene();
    std::unique_ptr<SkinAnimation> animation;

private:
    int renderMode;
    bool enableGlobalIllumination;
    MyOpenGLWidget *current_window;
    std::vector<Object *> objects;
    // std::vector<BoundBox> boxes;
    Object *selected_objects;
    std::vector<Object *> selected;
    // stroke
    std::unique_ptr<Stroke> active_stroke;
    std::string scene_name;
    Camera camera;
    Motion motion;
    // std::unique_ptr<SkinAnimation> animation;
    bool animation_init = false;
    float time_stamp = 0.0;
    BVHTree bvh;
    Shader sceneShader;
    Shader envShader;
    Shader shadowShader;
    Shader gbufferShader;
    GLuint envTextureId;
    std::pair<int, int> env_wh;
    std::vector<Eigen::Vector3f> env_pixels;
    PrecomputedRadianceTransfer prt;
    std::vector<float> light_coeff;
    std::unordered_map<Mesh *, std::vector<std::vector<float>>>
        light_transport_coeff;
    // std::vector<Light> lights;
    std::vector<std::unique_ptr<Light>> lights;
    glm::mat4x4 projection;
    glm::mat4x4 model;
    glm::mat4x4 view;
    glm::mat4x4 translation;
    glm::mat4x4 rotation;
    int screenWidth;
    int screenHeight;
    GLfloat skyboxVertices[108] = {
        // posx
        1.0f, -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
        1.0f, 1.0f, 1.0f, -1.0f, 1.0f, -1.0f, -1.0f,
        // negx
        -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f,
        1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
        // posy
        -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
        1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, -1.0f,
        // negy
        -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
        -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f,
        // posz
        -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
        1.0f, 1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
        // negz
        -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
        -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f};
};

struct BRDF {
    void setScene(Scene *s);
    float computeDiffuse(Eigen::Vector3f &normal, Ray &ray);
    float computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle,
                          Ray &ray);
    Scene *scene;
};

#endif
