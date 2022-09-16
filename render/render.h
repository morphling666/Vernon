#ifndef RENDER_H
#define RENDER_H

#include "Shader.h"

namespace Vernon {

struct UniformAttribute {
    void *ptr;
    uniformType type;
    std::string name;
};

struct VertexAttribute {
    size_t vert_size;

};

struct RenderConfig {
    Shader shader;
    std::vector<UniformAttribute> uniform_attribute;
    std::vector<VertexAttribute> vertex_attribute;
};

class Render {
public:
    Render();
    int commitToRenderBuffer(RenderConfig &config);
    void commitToRenderBuffer(int slot_id);
    void render(int mode);
protected:
    std::unordered_map<std::string, RenderConfig> configs;
    std::unordered_map<std::string, void *> render_buffer;
    std::unordered_map<std::string, std::vector<UniformAttribute>> uniform_buffer;

};

}


#endif
