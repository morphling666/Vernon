#include "Scene.h"


void Scene::setCurrentWindow(QOpenGLWidget *widget){
    current_window = widget;
}

void Scene::render(QOpenGLShaderProgram &shader){
    if(!current_window)
        return;
    
    for(auto &obj : objects){
        obj->render(current_window, shader);
    }
}

void Scene::get_uv(){
    if(!current_window)
        return;

    for(auto &obj : objects){
        obj->get_uv();
    }
}

void Scene::smooth(int level, bool is_global){
    if(!current_window)
        return;

    for(auto &obj : objects){
        obj->smooth(level, is_global);
    }
}

Scene::~Scene(){
    for(auto &obj : objects){
        delete obj;
    }
}
