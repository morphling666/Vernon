#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "mesh/mesh.h"

class Object {
public:
    virtual void render_vertex() = 0;
    virtual void render_edge() = 0;
    virtual void render_face() = 0;
    virtual void render(int renderMode) = 0;
    virtual void get_uv() = 0;
    virtual void smooth(int level, bool is_global) = 0;
    virtual void genLOD(int level) = 0;
    virtual void addScene(Scene *scene) = 0;
    Mesh *get_mesh() const { return mesh; }
    bool is_freezed() { return freeze; }
    void change_status(bool fr) { freeze = fr; }
protected:
    Eigen::Vector3f coordinate;
    Mesh *mesh;
    bool freeze = true;
};

#endif
