#include "triangle.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

void Triangle::render_vertex(QOpenGLShaderProgram &vertexShader){
    mesh->render_vertex(vertexShader);
}

void Triangle::render_edge(QOpenGLShaderProgram &edgeShader){
    mesh->render_edge(edgeShader);
}

void Triangle::render_face(QOpenGLShaderProgram &faceShader){
    mesh->render_face(faceShader);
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
