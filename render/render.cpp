#include "render.h"
#include "texture.h"

namespace Vernon {

CLASS_REGISTER(Sampler2D)

Sampler2D::Sampler2D(const std::string &path) {
    tex_name = path;
    sampler = -1;
    Texture tex;
    tex_id = tex.loadTexture(path);
    std::cout << "tex id = " << tex_id << std::endl;
}

UniformAttribute::UniformAttribute() {

}

UniformAttribute::UniformAttribute(UniformType type_, int count_, void *ptr_) {
    type = type_;
    count = count_;
    ptr = ptr_;
}

UniformAttribute::UniformAttribute(const UniformAttribute &attr) {
    type = attr.type;
    name = attr.name;
    count = attr.count;
    ptr = attr.ptr;
    value = attr.value;
}

UniformAttribute &UniformAttribute::operator=(const UniformAttribute &attr) {
    type = attr.type;
    name = attr.name;
    count = attr.count;
    ptr = attr.ptr;
    value = attr.value;
    return *this;
}

RenderNode::RenderNode() {}

void RenderNode::attachShader(const std::string &vert, const std::string &frag) {
    shader.shaderInit(vert, frag);
}

void RenderNode::allocateVertexBuffer(int vertex_size, int size_per_vertex) {
    vertex_buffer.resize(vertex_size * size_per_vertex);
    vertex_num = vertex_size;
    num_per_vertex = size_per_vertex;
}

void RenderNode::allocateElementBuffer(int elem_size) {
    element_buffer.resize(elem_size);
}

void RenderNode::commitToVertexBuffer(int slot_id, const UniformAttribute &attr) {
    vertex_buffer[slot_id * vertex_num] = 0;
}

void RenderNode::addAttribute(const UniformAttribute &attr) {
    uniform_attribute[attr.name] = attr;
}

void RenderNode::deleteAttribute(const std::string &name) {
    uniform_attribute.erase(name);
}

void RenderNode::commitToElementBuffer(int slot_id, int value) {
    VERNON_ASSERT(slot_id >= 0 && slot_id < static_cast<int>(element_buffer.size()), "element buffer overflow");
    element_buffer[slot_id] = value;
}

void RenderNode::render(int primitive_type) {
    shader.shaderBind();
    // send uniform value
    for(auto it = uniform_attribute.begin(); it != uniform_attribute.end(); ++it) {
        shader.SetUniformLocation(it->second.ptr, it->second.type, it->second.count, it->first);
    }
    // send vertex buffer and active vertex attribute
    GLuint VAO, VBO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat),
                 vertex_buffer.data(), GL_STATIC_DRAW);
    for (int i = 0; i < vertex_attribute.size(); ++i) {
        glVertexAttribPointer(i, vertex_attribute[i].size, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)vertex_attribute[i].offset);
        glEnableVertexAttribArray(i);
    }
    // send primitives element index buffer
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    // draw call
    glDrawElements(primitive_type, element_buffer.size(), GL_UNSIGNED_INT, 0);
    // release objects
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);

    shader.shaderRelease();
}

RenderGraph::RenderGraph() {

}

void RenderGraph::insertRenderNode(RenderNode *node) {

}

void RenderGraph::render() {

}

}
