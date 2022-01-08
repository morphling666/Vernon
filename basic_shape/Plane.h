#include "object.h"



class Plane: public Object{
public:
    Plane(){
        mesh = new Mesh();
    }
    void render(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    void get_uv();
    void smooth(int level, bool is_global);
    ~Plane(){
        delete mesh;
    }
};
