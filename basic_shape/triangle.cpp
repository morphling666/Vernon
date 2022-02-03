#include "triangle.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

void Triangle::render(QOpenGLWidget *window, QOpenGLShaderProgram &shader){
    mesh->render(window, shader);
}

void Triangle::reconstruct_mesh(string &pointsCloudFilePath){
    mesh->reconstruct_mesh(pointsCloudFilePath);
}

void Triangle::generateShpere(){
    mesh->generateShpere();
}

void Triangle::get_uv(){
    mesh->getUVMap(CotangentWeight);
}

void Triangle::smooth(int level, bool is_global){
    mesh->smooth(level, is_global);
}

void Triangle::genLOD(int level){
    mesh->genLOD(level);
}
