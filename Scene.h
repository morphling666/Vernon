#ifndef SCENE_H
#define SCENE_H

#include "basic_shape/object.h"
#include <vector>

struct Camera{
    Eigen::Vector3f position;
    Eigen::Vector3f direction;
};

class Scene{
public:
    Scene(){
        current_window = nullptr;
    }
    Scene(int scr_width, int scr_height){
        current_window = nullptr;
        screenWidth = scr_width;
        screenHeight = scr_height;
        curPos = {0.0, 0.0};
        prevPos = {0.0, 0.0};
    }
    Scene &operator=(const Scene &scene){
        screenWidth = scene.screenWidth;
        screenHeight = scene.screenHeight;
        curPos = scene.curPos;
        prevPos = scene.prevPos;
        return *this;
    }
    void AddObject(Object *obj){
        objects.emplace_back(obj);
    }
    // void AddLight(Light &l){
    //     light.push_back(l);
    // }
    void setCurrentWindow(QOpenGLWidget *widget);
    void render(QOpenGLShaderProgram &shader);
    void get_uv();
    void smooth(int level, bool is_global);
    void RayTracing(){}
    ~Scene();
private:
    QOpenGLWidget *current_window;
    std::vector<Object *> objects;
    Camera camera;
    std::pair<double,double> curPos;
    std::pair<double,double> prevPos;
    int screenWidth;
    int screenHeight;
};

#endif