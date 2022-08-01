#include "triangle.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

Triangle::Triangle() {
    mesh = new Mesh();
    trait = TRIANGLE;
}

Triangle::Triangle(const std::string &objectFilePath) {
    mesh = new Mesh(objectFilePath);
    trait = TRIANGLE;
}

void Triangle::render_vertex() { mesh->render_vertex(); }

void Triangle::render_edge() { mesh->render_edge(); }

void Triangle::render_face() { mesh->render_face(); }

void Triangle::render(int renderMode) { mesh->render(renderMode); }

void Triangle::reconstruct_mesh(const string &pointsCloudFilePath) {
    mesh->reconstruct_mesh(pointsCloudFilePath);
}

void Triangle::generateShpere() { mesh->generateShpere(); }

void Triangle::get_uv() { mesh->getUVMap(CotangentWeight); }

void Triangle::smooth(int level, bool is_global) {
    mesh->smooth(level, is_global);
}

void Triangle::genLOD(int level) { mesh->genLOD(level); }

void Triangle::addScene(Scene *scene) { mesh->addScene(scene); }
