#include "triangle.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

void Triangle::draw(GLFWwindow *window, GLuint programID, const char *shader_var, int screenWidth, int screenHeight,int mode)
{
    glm::mat4 transform = getTransformMatrix(window,screenWidth,screenWidth);
    unsigned transformLoc = glGetUniformLocation(programID,"transform");
	glUniformMatrix4fv(transformLoc,1,GL_FALSE,glm::value_ptr(transform));
	unsigned int VBO,VAO;
	glGenVertexArrays(1,&VAO);
	glGenBuffers(1,&VBO);
	glBindVertexArray(VAO);
	glBindBuffer(GL_ARRAY_BUFFER,VBO);
    GLfloat vertex_data[9];
    for(int i=0;i<face_index.size();++i){
        int idx = 0;
        for(int j=0;j<3;++j){
            for(int k=0;k<3;++k){
                vertex_data[idx++]=position[face_index[i](j)](k);
            }
        }
        glBufferData(GL_ARRAY_BUFFER,9*sizeof(GLfloat),vertex_data,GL_STATIC_DRAW);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,3*sizeof(float),(void*)0);
        glEnableVertexAttribArray(0);
        glDrawArrays(mode,0,3);
    }
	glDeleteVertexArrays(1,&VAO);
	glDeleteBuffers(1,&VBO);
}
void Triangle::MouseCallback(GLFWwindow *window, int button, int action, int mods,
						std::pair<double,double> &curPos,std::pair<double,double> &prevPos)
{

}
                
void Triangle::loadObjectFile(string objectFilePath){
    ifstream file(objectFilePath);
    if(!file.is_open()){
        cerr<<"object file open failed"<<endl;
        return;
    }
    string line;
    while(getline(file, line)){
        string value;
        stringstream ss(line);
        if(ss>>value){
            if(value == "v"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                position.emplace_back(point);
            }else if(value == "vn"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                normal.emplace_back(point);
            }else if(value == "vt"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                VectorXf tex(i);
                for(int k=0;k<i;++k){
                    tex(k) = point(k);
                }
                texture.emplace_back(tex);
            }else if(value == "f"){
                Vector3i idx;
                int i = 0;
                while(ss>>value){
                    idx(i++)=stoi(value)-1;
                }
                face_index.emplace_back(idx);
            }else if(value == "#"){
                continue;
            }else{
                cerr<<"keyword "<<value<<" do not support yet"<<endl;
                return;
            }
        }
    }
    file.close();
    // cout<<"triangle pos:"<<endl;
    // for(int i=0;i<position.size();++i){
    //     cout<<position[i](0)<<" "<<position[i](1)<<" "<<position[i](2)<<endl;
    // }
    // cout<<"face idx:"<<endl;
    // for(int i=0;i<face_index.size();++i){
    //     cout<<face_index[i](0)<<" "<<face_index[i](1)<<" "<<face_index[i](2)<<endl;
    // }
}

glm::mat4 Triangle::getTransformMatrix(GLFWwindow *window, int screenWidth, int screenHeight){
    glm::mat4 transform = glm::mat4(1.0f);
    glm::mat4 rotate = glm::mat4(1.0f);
    glm::mat4 scaleMat = glm::mat4(1.0f);

    if(glfwGetKey(window,GLFW_KEY_A) == GLFW_PRESS){
        angleY -= glm::radians(15.0f);
    }else if(glfwGetKey(window,GLFW_KEY_D) == GLFW_PRESS){
        angleY += glm::radians(15.0f);
    }else if(glfwGetKey(window,GLFW_KEY_W) == GLFW_PRESS){
        angleX -= glm::radians(15.0f);
    }else if(glfwGetKey(window,GLFW_KEY_S) == GLFW_PRESS){
        angleX += glm::radians(15.0f);
    }else if(glfwGetKey(window,GLFW_KEY_Z) == GLFW_PRESS){
        scale *= 1.2;
    }else if(glfwGetKey(window,GLFW_KEY_X) == GLFW_PRESS){
        scale *= 0.9;
    }
    glm::mat4 projection = glm::mat4(1.0f);
    projection = glm::perspective(glm::radians(45.0f), (float)screenWidth / screenHeight, 0.1f, 100.0f);
    glm::mat4 view = glm::mat4(1.0f);
    view = glm::translate(view, glm::vec3(0.0f, 0.0f, -3.0f));
    rotate = glm::rotate(rotate,angleX,glm::vec3(1.0f,0.0f,0.0f));
    rotate = glm::rotate(rotate,angleY,glm::vec3(0.0f,1.0f,0.0f));
    scaleMat = glm::scale(scaleMat,glm::vec3(scale,scale,scale));
	transform = projection * view * rotate * scaleMat;
    //transform = rotate * scaleMat;
    return transform;
}