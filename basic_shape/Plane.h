#include "object.h"

class Plane : public Object {
public:
    Plane();
    void render_vertex();
    void render_edge();
    void render_face();
    void render(int renderMode);
    void get_uv();
    void smooth(int level, bool is_global);
    void genLOD(int level);
    void addScene(Scene *scene);
    ~Plane() { delete mesh; }
};
