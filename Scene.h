#ifndef SCENE_H
#define SCENE_H

#include "basic_shape/object.h"
#include "light/light.h"
#include "physical_engine/motion.h"
#include <vector>
#include <QMatrix4x4>
#include <QVector3D>

//#define FACES_MODE  1
//#define EDGES_MODE  2
//#define VERTEX_MODE 4

struct Camera{
    QVector3D position;
    QVector3D direction;
};

class Scene{
public:
    Scene(){
        current_window = nullptr;
        renderMode = FACES_MODE;
    }
    Scene(int scr_width, int scr_height){
        current_window = nullptr;
        renderMode = FACES_MODE;
        screenWidth = scr_width;
        screenHeight = scr_height;
        camera.position = {0.0f, 0.0f, -4.0f};
        camera.direction = {0.0f, 0.0f, 1.0f};
    }
    Scene(const Scene &scene){
        screenWidth = scene.screenWidth;
        screenHeight = scene.screenHeight;
        camera.position = scene.camera.position;
        camera.direction = scene.camera.direction;
    }
    Scene &operator=(const Scene &scene){
        screenWidth = scene.screenWidth;
        screenHeight = scene.screenHeight;
        camera.position = scene.camera.position;
        camera.direction = scene.camera.direction;
        return *this;
    }
    void AddObject(Object *obj){
        objects.emplace_back(obj);
        Mesh *mesh = obj->get_mesh();
        motion.setMesh(mesh);
        motion.setFrame(1.0f / 60.0f);
    }
     void AddLight(Light &l){
         lights.emplace_back(l);
     }

    void setCurrentWindow(QOpenGLWidget *widget);
    void render_vertex(QOpenGLShaderProgram &vertexShader);
    void render_edge(QOpenGLShaderProgram &edgeShader);
    void render_face(QOpenGLShaderProgram &faceShader);
    void render_default();
    void setRenderMode(int mode);
    void get_uv();
    void smooth(int level, bool is_global);
    void genLOD(int level);
    void setMotion();
    void RayTracing(){}
    ~Scene();
private:
    int renderMode;
    QOpenGLWidget *current_window;
    std::vector<Object *> objects;
    Camera camera;
    Motion motion;
    std::vector<Light> lights;
    QMatrix4x4 projection;
    QMatrix4x4 model;
    QMatrix4x4 view;
    int screenWidth;
    int screenHeight;
};

#endif
