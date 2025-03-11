#include "render_group.h"
#include "logger/logger.h"
#include "scene/scene.h"
using namespace Vernon::Geometry;

namespace Vernon {
namespace Render {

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

void RenderCommandEmitter::bindVertexAttrs(
    const std::unordered_map<VertexAttrTag, int, VertexAttrTag::Hash> &locations) {
    if (!attr_buffer.size() || !locations.size()) {
        // if no data or no binding, direct return
        return;
    }
    VBOs.clear();
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glBindVertexArray(VAO);

    for (auto &tag_loc : locations) {
        int loc = tag_loc.second;
        const auto &attr_data = attr_buffer.attributeBuffer().at(tag_loc.first);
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
    const auto &index_buffer = attr_buffer.indexBuffer();
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, index_buffer.size() * sizeof(int),
                                     (void *)index_buffer.data(), GL_STATIC_DRAW);
}

void RenderCommandEmitter::drawCall(DrawMode mode) {
    const auto &index_buffer = attr_buffer.indexBuffer();
    VernonOpenGLBackend.glDrawElements(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0);
}

void RenderCommandEmitter::unbindVertexAttrs() {
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    for (int i = 0; i < VBOs.size(); ++i) {
        VernonOpenGLBackend.glDeleteBuffers(1, &VBOs[i]);
    }
}

void MaterialRenderGroup::addGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name, bool force_dyn) {
    if (!buffer_id_map[mesh].count(group_name)) {
        int buffer_id = buffer_id_manager.allocateID();
        buffer_id_map[mesh][group_name] = buffer_id;
        auto &group = mesh->materialGroup()[group_name];
        auto fill_buffer = [&](RenderCommandEmitter &emitter) {
            std::unordered_map<VertexId, VertexAttr> attrs;
            for (auto &fid : group.face_index) {
                const IndexFace &face = mesh->face(fid);
                for (auto &vid : face.vertexIndice()) {
                    attrs[vid] = mesh->faceVertexAttr(fid, vid);
                }
                emitter.attr_buffer.addFace(face, attrs, buffer_id);
            }
        };
        // only Identity transformed mesh will be stored in static buffer
        if (mesh->isStaticMesh() && !force_dyn) {
            fill_buffer(static_render_emmiter);
        } else {
            fill_buffer(dynamic_render_emmiter[buffer_id]);
        }
    }
}

void MaterialRenderGroup::removeGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name) {
    std::cout << "remove group" << std::endl;
    if (buffer_id_map[mesh].count(group_name)) {
        int buffer_id = buffer_id_map[mesh][group_name];
        std::cout << "buffer id=" << buffer_id << std::endl;
        auto &group = mesh->materialGroup()[group_name];
        auto remove_buffer = [&](RenderCommandEmitter &emitter) {
            std::unordered_map<VertexId, VertexAttr> attrs;
            for (auto &fid : group.face_index) {
                const IndexFace &face = mesh->face(fid);
                emitter.attr_buffer.removeFace(face, buffer_id);
            }
        };
        // if it isn't in dynamic group, it must in static group
        if (!dynamic_render_emmiter.count(buffer_id)) {
            std::cout << "remove=" << buffer_id << std::endl;
            remove_buffer(static_render_emmiter);
            std::cout << "remove end:" << buffer_id << std::endl;
        } else {
            remove_buffer(dynamic_render_emmiter[buffer_id]);
            dynamic_render_emmiter.erase(buffer_id);
        }
        buffer_id_map[mesh].erase(group_name);
        buffer_id_manager.deallocateID(buffer_id);
        std::cout << "remove group end" << std::endl;
    }
}

void MaterialRenderGroup::addVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid,
                                    const Eigen::Vector3f &position, const std::string &group_name) {
    if (buffer_id_map[mesh].count(group_name)) {
        int buffer_id = buffer_id_map[mesh][group_name];
        auto &group = mesh->materialGroup()[group_name];
        auto add_vertex = [&](RenderCommandEmitter &emitter) {
            emitter.attr_buffer.addVertex(vid, position, buffer_id);
        };
        // if it isn't in dynamic group, it must in static group
        if (!dynamic_render_emmiter.count(buffer_id)) {
            add_vertex(static_render_emmiter);
        } else {
            add_vertex(dynamic_render_emmiter[buffer_id]);
        }
    }
}

void MaterialRenderGroup::addFace(Geometry::SurfaceMesh *mesh, const Geometry::IndexFace &face,
                                  const std::unordered_map<Geometry::VertexId, Geometry::VertexAttr> &attrs,
                                  const std::string &group_name) {
    if (buffer_id_map[mesh].count(group_name)) {
        int buffer_id = buffer_id_map[mesh][group_name];
        auto &group = mesh->materialGroup()[group_name];
        auto add_face = [&](RenderCommandEmitter &emitter) { emitter.attr_buffer.addFace(face, attrs, buffer_id); };
        // if it isn't in dynamic group, it must in static group
        if (!dynamic_render_emmiter.count(buffer_id)) {
            add_face(static_render_emmiter);
        } else {
            add_face(dynamic_render_emmiter[buffer_id]);
        }
    }
}

void MaterialRenderGroup::removeFace(Geometry::SurfaceMesh *mesh, const Geometry::IndexFace &face,
                                     const std::string &group_name) {
    if (buffer_id_map[mesh].count(group_name)) {
        int buffer_id = buffer_id_map[mesh][group_name];
        auto &group = mesh->materialGroup()[group_name];
        auto remove_face = [&](RenderCommandEmitter &emitter) { emitter.attr_buffer.removeFace(face, buffer_id); };
        // if it isn't in dynamic group, it must in static group
        if (!dynamic_render_emmiter.count(buffer_id)) {
            remove_face(static_render_emmiter);
        } else {
            remove_face(dynamic_render_emmiter[buffer_id]);
        }
    }
}

void MaterialRenderGroup::updateTransform(Geometry::SurfaceMesh *mesh, const Eigen::Matrix4f &model,
                                          const std::string &group_name) {
    if (buffer_id_map[mesh].count(group_name)) {
        int buffer_id = buffer_id_map[mesh][group_name];
        // if it isn't in dynamic group, it must in static group
        if (!dynamic_render_emmiter.count(buffer_id)) {
            removeGroup(mesh, group_name);
            // force add to dynamic group
            addGroup(mesh, group_name, true);
        }
    }
}

void MaterialRenderGroup::updateFaceVertexAttr(const Geometry::SurfaceMesh *mesh, const VertexAttrTag &tag,
                                               Geometry::FaceId fid, Geometry::VertexId vid,
                                               const Eigen::VectorXf &data, const std::string &group_name) {
    if (buffer_id_map.at(mesh).count(group_name)) {
        int buffer_id = buffer_id_map[mesh][group_name];
        auto update_attr = [&](RenderCommandEmitter &emitter) {
            emitter.attr_buffer.updateFaceVertexAttr(tag, fid, vid, data, buffer_id);
        };
        // only Identity transformed mesh will be stored in static buffer
        if (!dynamic_render_emmiter.count(buffer_id)) {
            update_attr(static_render_emmiter);
        } else {
            update_attr(dynamic_render_emmiter[buffer_id]);
        }
    }
}

void MaterialRenderGroup::clear(Geometry::SurfaceMesh *mesh) {
    for (auto &buffers : buffer_id_map[mesh]) {
        int buffer_id = buffers.second;
        if (!dynamic_render_emmiter.count(buffer_id)) {
            static_render_emmiter.attr_buffer.clear(buffers.second);
        } else {
            dynamic_render_emmiter[buffers.second].attr_buffer.clear();
        }
    }
}

Eigen::Matrix4f MaterialRenderGroup::getTransform(int buffer_id) const {
    if (dynamic_render_emmiter.count(buffer_id)) {
        for (const auto &mesh_to_group : buffer_id_map) {
            for (const auto &group : mesh_to_group.second) {
                if (group.second == buffer_id) {
                    return mesh_to_group.first->model();
                }
            }
        }
    }
    return Eigen::Matrix4f::Identity();
}

MaterialRenderGroup::~MaterialRenderGroup() {
    for (auto &buffer : buffer_id_map) {
        const_cast<Geometry::SurfaceMesh *>(buffer.first)->removeManager(batcher);
    }
}

// surface mesh manager implement
void SurfaceMeshMaterialBatcher::addMesh(SurfaceMesh *mesh) {
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].material = group.second.material.sharedWrite();
            transparent_groups[id].batcher = this;
            /// TODO: get true transparency here
            transparent_groups[id].transparency = 0;
            transparent_groups[id].addGroup(mesh, group.first);
        } else {
            opaque_groups[id].transparency = 0;
            opaque_groups[id].batcher = this;
            opaque_groups[id].material = group.second.material.sharedWrite();
            opaque_groups[id].addGroup(mesh, group.first);
        }
    }
}

void SurfaceMeshMaterialBatcher::substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) {
    // remove old mesh data
    removeMesh(old_mesh);
    for (auto &new_group : new_mesh->materialGroup()) {
        const Material *raw_new_mat = new_group.second.material.read();
        auto id = new_group.second.material.id().value();
        if (raw_new_mat->isTransparent()) {
            if (transparent_groups.count(id) && transparent_groups[id].buffer_id_map.count(new_mesh)) {
                // change map only
                transparent_groups[id].buffer_id_map[old_mesh] = transparent_groups[id].buffer_id_map[new_mesh];
                transparent_groups[id].buffer_id_map.erase(new_mesh);
            } else {
                // material not exist which means new_mesh is not managed by batcher
                transparent_groups[id].addGroup(new_mesh, new_group.first);
                transparent_groups[id].buffer_id_map[old_mesh] = transparent_groups[id].buffer_id_map[new_mesh];
                transparent_groups[id].buffer_id_map.erase(new_mesh);
            }
        } else {
            if (opaque_groups.count(id) && opaque_groups[id].buffer_id_map.count(new_mesh)) {
                opaque_groups[id].buffer_id_map[old_mesh] = opaque_groups[id].buffer_id_map[new_mesh];
                opaque_groups[id].buffer_id_map.erase(new_mesh);
            } else {
                // material not exist which means new_mesh is not managed by batcher
                opaque_groups[id].addGroup(new_mesh, new_group.first);
                opaque_groups[id].buffer_id_map[old_mesh] = opaque_groups[id].buffer_id_map[new_mesh];
                opaque_groups[id].buffer_id_map.erase(new_mesh);
            }
        }
    }
}

void SurfaceMeshMaterialBatcher::addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) {
    for (auto &group : mesh->materialGroup()) {
        if (group.second.vertex_index.count(vid)) {
            const Material *raw_mat = group.second.material.read();
            auto id = group.second.material.id().value();
            if (raw_mat->isTransparent()) {
                transparent_groups[id].addVertex(mesh, vid, position, group.first);
            } else {
                opaque_groups[id].addVertex(mesh, vid, position, group.first);
            }
        }
    }
}

void SurfaceMeshMaterialBatcher::addFace(SurfaceMesh *mesh, const IndexFace &face,
                                         const std::unordered_map<VertexId, VertexAttr> &attrs,
                                         const std::string &group_name) {
    auto &group = mesh->materialGroup()[group_name];
    const Material *raw_mat = group.material.read();
    auto id = group.material.id().value();
    if (raw_mat->isTransparent()) {
        transparent_groups[id].addFace(mesh, face, attrs, group_name);
    } else {
        opaque_groups[id].addFace(mesh, face, attrs, group_name);
    }
}

void SurfaceMeshMaterialBatcher::removeFace(SurfaceMesh *mesh, const IndexFace &face) {
    for (auto &group : mesh->materialGroup()) {
        if (group.second.face_index.count(face.fid)) {
            const Material *raw_mat = group.second.material.read();
            auto id = group.second.material.id().value();
            if (raw_mat->isTransparent()) {
                transparent_groups[id].removeFace(mesh, face, group.first);
            } else {
                opaque_groups[id].removeFace(mesh, face, group.first);
            }
        }
    }
}

void SurfaceMeshMaterialBatcher::updateTransform(Geometry::SurfaceMesh *mesh, const Eigen::Matrix4f &model) {
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].updateTransform(mesh, model, group.first);
        } else {
            opaque_groups[id].updateTransform(mesh, model, group.first);
        }
    }
}

void SurfaceMeshMaterialBatcher::removeMesh(SurfaceMesh *mesh) {
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].removeGroup(mesh, group.first);
        } else {
            std::cout << "batcher remove, id=" << id << std::endl;
            std::cout << "exist=" << opaque_groups.count(id) << std::endl;
            opaque_groups[id].removeGroup(mesh, group.first);
            std::cout << "end" << std::endl;
        }
    }
}

void SurfaceMeshMaterialBatcher::updateFaceVertexAttr(Geometry::SurfaceMesh *mesh, const VertexAttrTag &tag,
                                                      Geometry::FaceId fid, Geometry::VertexId vid,
                                                      const Eigen::VectorXf &data) {
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].updateFaceVertexAttr(mesh, tag, fid, vid, data, group.first);
        } else {
            opaque_groups[id].updateFaceVertexAttr(mesh, tag, fid, vid, data, group.first);
        }
    }
}

void SurfaceMeshMaterialBatcher::clear(SurfaceMesh *mesh) {
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].clear(mesh);
        } else {
            opaque_groups[id].clear(mesh);
        }
    }
}

void MeshManager::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo) {
        if (auto mesh = dynamic_cast<Geometry::SurfaceMesh *>(geo)) {
            addSurfaceMesh(mesh);
        }
    });
}

void MeshManager::removeObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo) {
        if (auto mesh = dynamic_cast<Geometry::SurfaceMesh *>(geo)) {
            removeSurfaceMesh(mesh);
        }
    });
}

void MeshManager::addSurfaceMesh(Geometry::SurfaceMesh *mesh) {
    mesh->addManager(&batcher);
    meshes.insert(mesh);
}

void MeshManager::removeSurfaceMesh(Geometry::SurfaceMesh *mesh) {
    batcher.removeMesh(mesh);
    meshes.erase(mesh);
}

} // namespace Render
} // namespace Vernon