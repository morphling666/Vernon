#ifndef PLANE_H
#define PLANE_H

#include "object.h"

class Plane : public Object {
public:
    Plane();
    Plane(size_t m, size_t n, size_t m_res = 1, size_t n_res = 1);
    Plane(size_t m, size_t n, size_t m_res, size_t n_res,
          const std::vector<std::vector<float>> &heights);
    void resize(size_t m, size_t n);
    void constructPlane(size_t m_res, size_t n_res);
    void render_vertex();
    void render_edge();
    void render_face();
    void render(int renderMode);
    void get_uv();
    void smooth(int level, bool is_global);
    void genLOD(int level);
    void addScene(Scene *scene);
    ~Plane() { delete mesh; }
    std::vector<std::vector<float>> height_map;
    size_t M;
    size_t N;
};

#endif
