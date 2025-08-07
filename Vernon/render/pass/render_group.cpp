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

void NonDeformableMeshBatcher::addVertex(geometry::SurfaceMesh *mesh, geometry::VertexId vid,
                                         const Eigen::Vector3f &position) {
    if (buffer_id_map_.count(mesh)) {
        // if already add face, update vertex here
        for (auto &[name, group] : mesh->meshGroups()) {
            if (buffer_id_map_[mesh].count(name)) {
                BufferId bid = buffer_id_map_[mesh][name];
                mesh_data_buffer_.addVertex(vid, position, bid);
            }
        }
    }
}

void NonDeformableMeshBatcher::removeVertex(geometry::SurfaceMesh *mesh, geometry::VertexId vid) {
    if (buffer_id_map_.count(mesh)) {
        // if already add face, update vertex here
        for (auto &[name, group] : mesh->meshGroups()) {
            if (buffer_id_map_[mesh].count(name)) {
                BufferId bid = buffer_id_map_[mesh][name];
                mesh_data_buffer_.removeVertex(vid, bid);
            }
        }
    }
}

void NonDeformableMeshBatcher::addFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face,
                                       const std::unordered_map<geometry::VertexId, geometry::VertexAttr> &attrs,
                                       const std::string &group_name) {
    BufferId bid = -1;
    if (!buffer_id_map_.count(mesh) || (buffer_id_map_.count(mesh) && buffer_id_map_[mesh].count(group_name))) {
        bid = buffer_id_manager_.allocateID();
        buffer_id_map_[mesh][group_name] = bid;
    } else {
        bid = buffer_id_map_[mesh][group_name];
    }
    mesh_data_buffer_.addFace(face, attrs, bid);
}

void NonDeformableMeshBatcher::removeFace(geometry::SurfaceMesh *mesh, const geometry::IndexFace &face) {
    BufferId bid = getBufferId(mesh, face.fid);
    VERNON_EXPECT(bid != -1, "No buffer id found");
    mesh_data_buffer_.removeFace(face, bid);
}

void NonDeformableMeshBatcher::substitute(geometry::SurfaceMesh *old_mesh, geometry::SurfaceMesh *new_mesh) {
    // directly remove old mesh
    if (buffer_id_map_.count(old_mesh)) {
        for (auto &[gname, bid] : buffer_id_map_[old_mesh]) {
            for (const auto &fid : old_mesh->meshGroups().at(gname).face_index) {
                const auto &face = old_mesh->indexFace(fid);
                mesh_data_buffer_.removeFace(face, bid);
            }
        }
    }
}

void NonDeformableMeshBatcher::updateFaceVertexAttr(geometry::SurfaceMesh *mesh, const VertexAttrTag &tag,
                                                    geometry::FaceId fid, geometry::VertexId vid,
                                                    const Eigen::VectorXf &data) {
    BufferId bid = getBufferId(mesh, fid);
    mesh_data_buffer_.updateFaceVertexAttr(tag, fid, vid, data);
}

void NonDeformableMeshBatcher::updateFaceVertexAttr(
    geometry::SurfaceMesh *mesh, geometry::FaceId fid,
    const std::unordered_map<geometry::VertexId, geometry::VertexAttr> &attrs) {
    for (const auto &[vid, attr] : attrs) {
        for (const auto &at : attr) {
            updateFaceVertexAttr(mesh, at.first, fid, vid, at.second);
        }
    }
}

void NonDeformableMeshBatcher::clear(geometry::SurfaceMesh *mesh) {
    if (buffer_id_map_.count(mesh)) {
        // if already add face, update vertex here
        for (auto &[name, group] : mesh->meshGroups()) {
            if (buffer_id_map_[mesh].count(name)) {
                BufferId bid = buffer_id_map_[mesh][name];
                for (const auto &fid : group.face_index) {
                    mesh_data_buffer_.removeFace(mesh->indexFace(fid), bid);
                }
            }
        }
    }
}

Eigen::Vector3f NonDeformableMeshBatcher::vertex(const geometry::SurfaceMesh *mesh, geometry::VertexId vid) const {
    if (buffer_id_map_.count(mesh)) {
        // if already add face, update vertex here
        for (auto &[name, group] : mesh->meshGroups()) {
            if (buffer_id_map_.at(mesh).count(name)) {
                BufferId bid = buffer_id_map_.at(mesh).at(name);
                return mesh_data_buffer_.vertex(vid, bid);
            }
        }
    }
    return Eigen::Vector3f::Constant(std::numeric_limits<float>::quiet_NaN());
}

std::unordered_map<geometry::VertexId, geometry::VertexAttr>
NonDeformableMeshBatcher::faceVertexAttr(const geometry::SurfaceMesh *mesh, geometry::FaceId fid) const {
    std::unordered_map<VertexId, VertexAttr> attrs;
    const auto &index_face = mesh->indexFace(fid);
    for (const auto &vid : index_face.vertexIndice()) {
        attrs[vid] = faceVertexAttr(mesh, index_face.fid, vid);
    }
    return attrs;
}

geometry::VertexAttr NonDeformableMeshBatcher::faceVertexAttr(const geometry::SurfaceMesh *mesh, geometry::FaceId fid,
                                                              geometry::VertexId vid) const {
    BufferId bid = getBufferId(mesh, fid);
    VERNON_EXPECT(bid != -1, "Buffer id should not be -1");
    return mesh_data_buffer_.faceVertexAttr(fid, vid, bid);
}

Eigen::VectorXf NonDeformableMeshBatcher::faceVertexAttr(const geometry::SurfaceMesh *mesh, const VertexAttrTag &tag,
                                                         geometry::FaceId fid, geometry::VertexId vid) const {
    BufferId bid = getBufferId(mesh, fid);
    VERNON_EXPECT(bid != -1, "Buffer id should not be -1");
    return mesh_data_buffer_.faceVertexAttr(tag, fid, vid, bid);
}

geometry::BufferId NonDeformableMeshBatcher::getBufferId(const geometry::SurfaceMesh *mesh,
                                                         geometry::FaceId fid) const {
    if (buffer_id_map_.count(mesh)) {
        for (auto &group : mesh->meshGroups()) {
            if (group.second.face_index.count(fid)) {
                if (buffer_id_map_.at(mesh).count(group.first)) {
                    return buffer_id_map_.at(mesh).at(group.first);
                }
            }
        }
    }
    return -1;
}

MaterialRenderGroup::MaterialRenderGroup() : batcher(std::make_shared<NonDeformableMeshBatcher>()) {}

void MaterialRenderGroup::setMaterial(Material *mat, float transp) {
    material = mat;
    transparency = transp;
}

MaterialRenderGroup::~MaterialRenderGroup() {}

SurfaceMeshPass::SurfaceMeshPass() {}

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
