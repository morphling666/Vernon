#include "render_group.h"
#include "logger/logger.h"
#include "scene/scene.h"
using namespace vernon::geometry;

namespace vernon {
namespace render {

GLenum gl_modes[] = {GL_POINTS,
                     GL_LINE_STRIP,
                     GL_LINE_LOOP,
                     GL_LINES,
                     GL_LINE_STRIP_ADJACENCY,
                     GL_LINES_ADJACENCY,
                     GL_TRIANGLE_STRIP,
                     GL_TRIANGLE_FAN,
                     GL_TRIANGLES,
                     GL_TRIANGLE_STRIP_ADJACENCY,
                     GL_TRIANGLES_ADJACENCY,
                     GL_PATCHES};

void RenderCommandEmitter::bindVertexAttrs(const std::unordered_map<VertexAttrTag, int> &locations) {
    if (!attr_buffer->size() || !locations.size()) {
        // if no data or no binding, direct return
        return;
    }
    VBOs.clear();
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glBindVertexArray(VAO);

    for (const auto &tag_loc : locations) {
        int loc = tag_loc.second;
        const auto &attr_data = attr_buffer->attributeBuffer().at(tag_loc.first);
        int elem_num = attr_data.elemNum();
        GLuint VBO;
        VernonOpenGLBackend.glGenBuffers(1, &VBO);
        VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
        VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, attr_data.size() * elem_num * sizeof(GLfloat),
                                         (void *)attr_data.attr().data(), GL_STATIC_DRAW);
        VernonOpenGLBackend.glVertexAttribPointer(loc, elem_num, GL_FLOAT, GL_FALSE, elem_num * sizeof(float),
                                                  (void *)0);
        VernonOpenGLBackend.glEnableVertexAttribArray(loc);

        VBOs.emplace_back(VBO);
    }
    const auto &index_buffer = attr_buffer->indexBuffer();
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, index_buffer.size() * sizeof(int),
                                     (void *)index_buffer.data(), GL_STATIC_DRAW);
}

void RenderCommandEmitter::drawCall(DrawMode mode) {
    const auto &index_buffer = attr_buffer->indexBuffer();
    VernonOpenGLBackend.glDrawElements(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0);
}

void RenderCommandEmitter::unbindVertexAttrs() {
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    for (int i = 0; i < VBOs.size(); ++i) {
        VernonOpenGLBackend.glDeleteBuffers(1, &VBOs[i]);
    }
}

bool RenderCommandEmitter::empty() const { return !attr_buffer || !attr_buffer->size(); }

void MaterialRenderGroup::setMaterial(Material *mat, float transp) {
    material = mat;
    transparency = transp;
}

void SurfaceMeshPass::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { addSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        addObject(sub_obj);
    }
}

void SurfaceMeshPass::removeObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { removeSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        removeObject(sub_obj);
    }
}

} // namespace render
} // namespace vernon
