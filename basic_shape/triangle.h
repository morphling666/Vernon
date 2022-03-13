#ifndef TRIANGLE_H
#define TRIANGLE_H

#include "object.h"
#include <string>
#include <vector>

class Triangle : public Object {
public:
    Triangle() { mesh = new Mesh(); }
    Triangle(std::string objectFilePath) { mesh = new Mesh(objectFilePath); }
    void loadObjectFile(std::string objectFilePath) {
        mesh->addMesh(objectFilePath);
    }
    void reconstruct_mesh(std::string &pointsCloudFilePath);
    void generateShpere();
    void addScene(Scene *scene);
    void render_vertex();
    void render_edge();
    void render_face();
    void render(int renderMode);
    void get_uv();
    void smooth(int level, bool is_global);
    void genLOD(int level);
    ~Triangle() { delete mesh; }
};

#endif
