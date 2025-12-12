#include "render_group.h"
#include "backends/OpenGL/opengl_impl.h"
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

void RenderCommandEmitter::bindVertexAttrs(GLuint prog_id, const std::unordered_map<VertexAttrTag, int> &locations) {
    if (empty()) {
        // if no data or no binding, direct return
        return;
    }
    if (VAO_index.count(prog_id)) {
        // directly bind buffer
        glBindVertexArray(VAOs[VAO_index[prog_id]]);
        return;
    }
    GLuint VAO;
    glGenVertexArrays(1, &VAO);
    glBindVertexArray(VAO);
    VAO_index[prog_id] = VAOs.size();
    VAOs.emplace_back(VAO);
    // Bind index buffer
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    for (const auto &tag_loc : locations) {
        int loc = tag_loc.second;
        const auto &attr_data = attr_buffer->attributeBuffer().at(tag_loc.first);
        int elem_num = attr_data.elemNum();
        glBindBuffer(GL_ARRAY_BUFFER, VBOs[VBO_index[tag_loc.first]]);
        glVertexAttribPointer(loc, elem_num, GL_FLOAT, GL_FALSE, elem_num * sizeof(float), (void *)0);
        glEnableVertexAttribArray(loc);
    }
}

void RenderCommandEmitter::setAttrBuffer(const geometry::SurfaceMeshAttrBuffer *attrs) {
    // clear VBOs and EBO
    clear();

    attr_buffer = attrs;
    // create VBOs when init
    for (const auto &attr : attr_buffer->attributeBuffer()) {
        const auto &attr_data = attr.second;
        int elem_num = attr_data.elemNum();
        GLuint VBO;
        glGenBuffers(1, &VBO);
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        glBufferData(GL_ARRAY_BUFFER, attr_data.size() * elem_num * sizeof(GLfloat), (void *)attr_data.attr().data(),
                     GL_STATIC_DRAW);

        VBO_index[attr.first] = VBOs.size();
        VBOs.emplace_back(VBO);
    }
    // create EBO when init
    const auto &index_buffer = attr_buffer->indexBuffer();
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, index_buffer.size() * sizeof(int), (void *)index_buffer.data(),
                 GL_STATIC_DRAW);
}

void RenderCommandEmitter::drawCall(DrawMode mode) {
    const auto &index_buffer = attr_buffer->indexBuffer();
    glDrawElements(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0);
}

void RenderCommandEmitter::clear() {
    // delete old buffer when attr buffer update
    if (attr_buffer != nullptr) {
        // delete old buffer when attr buffer update
        glDeleteBuffers(1, &EBO);
        for (int i = 0; i < VAOs.size(); ++i) {
            glDeleteVertexArrays(1, &VAOs[i]);
        }
        for (int i = 0; i < VBOs.size(); ++i) {
            glDeleteBuffers(1, &VBOs[i]);
        }
    }
}

RenderCommandEmitter::~RenderCommandEmitter() { clear(); }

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
