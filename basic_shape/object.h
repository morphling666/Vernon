#ifndef OBJECT_HEADER
#define OBJECT_HEADER

#include "mesh/mesh.h"

class Object{
public:
    virtual void render_vertex(QOpenGLShaderProgram &vertexShader) = 0;
    virtual void render_edge(QOpenGLShaderProgram &edgeShader) = 0;
    virtual void render_face(QOpenGLShaderProgram &faceShader) = 0;
    virtual void get_uv() = 0;
    virtual void smooth(int level, bool is_global) = 0;
    virtual void genLOD(int level) = 0;
    Mesh *get_mesh() { return mesh; }
protected:
    Eigen::Vector3f coordinate;
    Mesh *mesh;
};


#endif
