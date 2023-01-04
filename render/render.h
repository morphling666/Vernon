#ifndef RENDER_H
#define RENDER_H

#include "Shader.h"
#include <eigen3/Eigen/Eigen>
#include <any>

namespace Vernon {

struct UniformAttribute {
    UniformAttribute();
    UniformAttribute(UniformType type, int count, void *ptr);
    UniformAttribute(const UniformAttribute &attr);
    UniformAttribute &operator=(const UniformAttribute &attr);
    UniformType type;
    int count;
    //void *ptr;
    std::any ptr;
    std::string name;
};

struct VertexAttribute {
    size_t size;
    size_t offset;
};

enum RenderStatus {RENDER_ENABLE, RENDER_DISABLE, RENDER_SUSPEND};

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

}


#endif
