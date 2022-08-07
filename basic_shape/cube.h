#ifndef CUBE_H
#define CUBE_H

#include "object.h"

class Cube : public Object {
public:
    Cube();
    void render_vertex();
    void render_edge();
    void render_face();
    void render(int renderMode);
    void get_uv();
    void smooth(int level, bool is_global);
    void genLOD(int level);
    void addScene(Scene *scene);
    void quadMesh();
    void triangleMesh();
    ~Cube();

private:
    Eigen::Vector3f cube_vertex[8] = {
        {-0.5f, -0.5f, -0.5f}, {-0.5f, -0.5f, 0.5f},
        {0.5f, -0.5f, 0.5f},   {0.5f, -0.5f, -0.5f},

        {-0.5f, 0.5f, -0.5f},  {-0.5f, 0.5f, 0.5f},
        {0.5f, 0.5f, 0.5f},    {0.5f, 0.5f, -0.5f},
    };
};

#endif
