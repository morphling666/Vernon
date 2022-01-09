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

void Scene::render_default(){
    if(!current_window)
        return;
    unsigned int VBO,VAO;
    glGenVertexArrays(1,&VAO);
    glGenBuffers(1,&VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER,VBO);
    GLfloat lines[12] = {0.0f};
    for(float z = -1.0f; z < 1.1f; z += 0.1f){
        lines[0] = -1.0f;
        lines[2] = z;
        lines[3] = 1.0f;
        lines[5] = z;
        lines[6] = z;
        lines[8] = -1.0f;
        lines[9] = z;
        lines[11] = 1.0f;
        glBufferData(GL_ARRAY_BUFFER, sizeof(lines), lines, GL_STATIC_DRAW);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE, 3*sizeof(float), (void*)0);
        glEnableVertexAttribArray(0);
        glDrawArrays(GL_LINES,0,4);
    }
    glDeleteVertexArrays(1,&VAO);
    glDeleteBuffers(1,&VBO);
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

void Scene::genLOD(int level){
    if(!current_window)
        return;

    for(auto &obj : objects){
        obj->genLOD(level);
    }
}

Scene::~Scene(){
    for(auto &obj : objects){
        delete obj;
    }
}
