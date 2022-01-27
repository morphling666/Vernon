#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "mesh/mesh.h"

class Object{
public:
    virtual void render(QOpenGLWidget *window, QOpenGLShaderProgram &shader) = 0;
    virtual void get_uv() = 0;
    virtual void smooth(int level, bool is_global) = 0;
    virtual void genLOD(int level) = 0;
protected:
    Eigen::Vector3f coordinate;
    Mesh *mesh;
};


#endif
