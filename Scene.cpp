#include "Scene.h"
#include <iostream>
using namespace std;

void Scene::setCurrentWindow(QOpenGLWidget *widget){
    current_window = widget;
}

void Scene::render_vertex(QOpenGLShaderProgram &vertexShader){
    if(!current_window)
        return;
    glm::vec3 color_r(1.0f, 0.0f, 0.0f);
    glm::vec3 color_g(0.0f, 1.0f, 0.0f);
    glm::vec3 color_b(0.0f, 0.0f, 1.0f);
    GLint colorLoc = glGetUniformLocation(vertexShader.programId(),"color");
    int i = 0;
    if(renderMode & VERTEX_MODE){
        for(auto &obj : objects){
            if(i == 0){
                glUniform3fv(colorLoc, 1, glm::value_ptr(color_r));
            }/*else if(i == 1){
                glUniform3fv(colorLoc, 1, glm::value_ptr(color_g));
            }else{
                glUniform3fv(colorLoc, 1, glm::value_ptr(color_b));
            }*/
            obj->render_vertex(vertexShader);
            ++i;
        }
    }
}
void Scene::render_edge(QOpenGLShaderProgram &edgeShader){
    if(!current_window)
        return;
    if(renderMode & EDGES_MODE){
        for(auto &obj : objects){
            obj->render_edge(edgeShader);
        }
    }
}
void Scene::render_face(QOpenGLShaderProgram &faceShader){
    if(!current_window)
        return;
    if(renderMode & FACES_MODE){
        for(auto &light : lights){
            GLint lightPos = glGetUniformLocation(faceShader.programId(),"lightPos");
            GLint cameraPos = glGetUniformLocation(faceShader.programId(),"cameraPos");
            GLint intensity = glGetUniformLocation(faceShader.programId(),"intensity");
            GLfloat view[3] = {0.0f, -0.1f, -3.0f};
            glUniform3fv(lightPos, 1, light.position.data());
            glUniform3fv(cameraPos, 1, view);
            glUniform1fv(intensity,1, &light.intensity[0]);
        }
        for(auto &obj : objects){
            obj->render_face(faceShader);
        }
    }
}

void Scene::setRenderMode(int mode){
    renderMode = mode;
    //cout<<renderMode<<endl;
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

void Scene::setMotion(){
    motion.update();
}

Scene::~Scene(){
    for(auto &obj : objects){
        delete obj;
    }
}
