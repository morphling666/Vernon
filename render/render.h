#ifndef RENDER_H
#define RENDER_H

#include "Shader.h"
#include "reflection/reflection.h"
#include <any>
#include <eigen3/Eigen/Eigen>

namespace Vernon {

struct Sampler2D {
    Sampler2D() {
        sampler = -1;
        tex_id = -1;
    }
    Sampler2D(const std::string &path);
    Sampler2D(const Sampler2D &s) {
        tex_name = s.tex_name;
        sampler = s.sampler;
        tex_id = s.tex_id;
    }
    Sampler2D &operator=(const Sampler2D &s) {
        sampler = s.sampler;
        tex_name = s.tex_name;
        tex_id = s.tex_id;
        return *this;
    }
    void generateSamplerID(Shader &shader) { sampler = shader.allocateSamplerID(); }
    int sampler;
    int tex_id;
    std::string tex_name;
};

CLASS_REFLECTION(Sampler2D)
FIELD_BEGIN(Sampler2D, "Sampler2D")
FIELD(tex_name, Sampler2D, PROPERTY("Img Panel", "IMG (*.jpg *.jpeg *.png)"), PROPERTY("Hint", "texture path"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

struct UniformAttribute {
    UniformAttribute();
    UniformAttribute(UniformType type, int count, void *ptr);
    UniformAttribute(const UniformAttribute &attr);
    UniformAttribute &operator=(const UniformAttribute &attr);
    UniformType type;
    int count;
    void *ptr;
    std::any value;
    std::string name;
};

struct VertexAttribute {
    size_t size;
    size_t offset;
};

enum RenderStatus { RENDER_ENABLE, RENDER_DISABLE, RENDER_SUSPEND };

struct RenderNode {
public:
    RenderNode();
    void attachShader(const std::string &vert, const std::string &frag);
    void allocateVertexBuffer(int vertex_size, int size_per_vertex);
    void allocateElementBuffer(int elem_size);
    void commitToVertexBuffer(int slot_id, const UniformAttribute &attr);
    void addAttribute(const UniformAttribute &attr);
    void deleteAttribute(const std::string &name);
    void commitToElementBuffer(int slot_id, int value);
    void render(int primitive_type);

private:
    Shader shader;
    std::unordered_map<std::string, UniformAttribute> uniform_attribute;
    std::vector<VertexAttribute> vertex_attribute;
    std::vector<float> vertex_buffer;
    std::vector<int> element_buffer;
    int vertex_num;
    int num_per_vertex;
    RenderStatus status;
    std::string node_name;
    int index;
    RenderNode *next;
};

class RenderGraph {
public:
    RenderGraph();
    void insertRenderNode(RenderNode *node);
    void render();

protected:
    std::unordered_map<int, RenderNode> configs;
};

} // namespace Vernon

#endif
