#include "render_group.h"
#include "logger/logger.h"
#include "scene/scene.h"
using namespace Vernon::Geometry;

namespace Vernon {
namespace Render {

VertexAttr::VertexAttr() {}

void VertexAttr::setAttr(VertexAttrTag tag, Eigen::VectorXf data) { _attrs[static_cast<int>(tag)] = std::move(data); }

void VertexAttr::removeAttr(VertexAttrTag tag) { _attrs.erase(static_cast<int>(tag)); }

bool VertexAttr::hasAttr(VertexAttrTag tag) const { return _attrs.count(static_cast<int>(tag)); }

const Eigen::VectorXf &VertexAttr::getAttr(VertexAttrTag tag) const { return _attrs.at(static_cast<int>(tag)); }

auto VertexAttr::begin() { return _attrs.begin(); }

auto VertexAttr::end() { return _attrs.end(); }

auto VertexAttr::begin() const { return _attrs.begin(); }

auto VertexAttr::end() const { return _attrs.end(); }

auto VertexAttr::cbegin() const { return _attrs.cbegin(); }

auto VertexAttr::cend() const { return _attrs.cend(); }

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

void RenderGroupBase::bindVertexAttrs() {
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    // assign buffer for each attribute
    for (int i = 0; i < _attr_buffers.size(); ++i) {
        int elem_num = _attr_buffers[i].elemNum();
        VernonOpenGLBackend.glGenBuffers(1, &VBOs[i]);
        VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBOs[i]);
        VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, _attr_buffers[i].size() * sizeof(GLfloat),
                                         (void *)_attr_buffers[i].attr().data(), GL_STATIC_DRAW);
        VernonOpenGLBackend.glVertexAttribPointer(i, elem_num, GL_FLOAT, GL_FALSE, elem_num * sizeof(float), (void *)0);
        VernonOpenGLBackend.glEnableVertexAttribArray(i);
    }

    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, index_buffer.size() * sizeof(int), index_buffer.data(),
                                     GL_STATIC_DRAW);
}

void RenderGroupBase::bindVertexAttrs(const std::unordered_map<int, int> &locations) {
    VBOs.clear();
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glBindVertexArray(VAO);

    for (auto &tag_loc : locations) {
        int tag = tag_loc.first;
        int loc = tag_loc.second;
        int elem_num = _attr_buffers[tag].elemNum();
        GLuint VBO;
        VernonOpenGLBackend.glGenBuffers(1, &VBO);
        VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
        VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, _attr_buffers[tag].size() * elem_num * sizeof(GLfloat),
                                         (void *)_attr_buffers[tag].attr().data(), GL_STATIC_DRAW);
        VernonOpenGLBackend.glVertexAttribPointer(loc, elem_num, GL_FLOAT, GL_FALSE, elem_num * sizeof(float),
                                                  (void *)0);
        VernonOpenGLBackend.glEnableVertexAttribArray(loc);

        VBOs.emplace_back(VBO);
    }

    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, index_buffer.size() * sizeof(int), index_buffer.data(),
                                     GL_STATIC_DRAW);
}

void RenderGroupBase::drawCall(DrawMode mode) {
    VernonOpenGLBackend.glDrawElements(gl_modes[static_cast<int>(mode)], index_buffer.size(), GL_UNSIGNED_INT, 0);
}

void RenderGroupBase::unbindVertexAttrs() {
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    for (int i = 0; i < VBOs.size(); ++i)
        VernonOpenGLBackend.glDeleteBuffers(1, &VBOs[i]);
}

FaceRenderGroup::FaceRenderGroup(VertexAttrCallback attr_get) {
    if (!attr_get) {
        // default callback, dump position, normal, uv in render buffer
        vertex_attr_callback = [this](Geometry::SurfaceMesh *mesh, Geometry::VertexId vid,
                                      Geometry::FaceId fid) -> VertexAttr { return getVertexAttr(mesh, vid, fid); };
    } else {
        vertex_attr_callback = std::move(attr_get);
    }
}

void FaceRenderGroup::addGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name) {
    for (auto &face_id : mesh->materialGroup()[group_name].face_index) {
        addFace(mesh, face_id);
    }
}

void FaceRenderGroup::removeGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name) {
    for (auto &face_id : mesh->materialGroup()[group_name].face_index) {
        removeFace(mesh, face_id);
    }
}

void FaceRenderGroup::addFace(Geometry::SurfaceMesh *mesh, Geometry::FaceId fid) {
    const IndexFace &face = mesh->face(fid);

    int mesh_id = -1;
    if (!surface_mesh_id.count(mesh)) {
        surface_mesh_id[mesh] = mesh_id_manager.allocateID();
    }
    mesh_id = surface_mesh_id[mesh];
    // face not exist, append face data
    if (!existed_face[mesh_id].count(fid)) {
        auto add_attr = [mesh, mesh_id, fid, this](VertexId vid) {
            VertexAttr attrs = vertex_attr_callback(mesh, vid, fid);
            for (auto &attr : attrs) {
                int elem_num = attr.second.size();
                if (!_attr_buffers.count(attr.first))
                    _attr_buffers.emplace(attr.first, VertexAttrBuffer(elem_num));
                _attr_buffers[attr.first].append(attr.second);
            }
            size_t base_offset = _attr_buffers.begin()->second.size() - 1;
            vertex_to_offset[mesh_id][vid][fid] = base_offset;
            offset_to_vertex[base_offset] = VertexInfo{mesh_id, fid, vid};
        };

        existed_face[mesh_id].insert(face.fid);
        std::unordered_set<VertexId> visited_vertices;
        for (auto &triangle : face.triangles) {
            if (!visited_vertices.count(triangle.a)) {
                visited_vertices.insert(triangle.a);
                add_attr(triangle.a);
            }
            if (!visited_vertices.count(triangle.b)) {
                visited_vertices.insert(triangle.b);
                add_attr(triangle.b);
            }
            if (!visited_vertices.count(triangle.c)) {
                visited_vertices.insert(triangle.c);
                add_attr(triangle.c);
            }
            TriangleKey tid = triangle.triangleKey();
            size_t cur_offset = index_buffer.size() / 3;
            triangle_to_offset[mesh_id][tid] = cur_offset;
            offset_to_triangle[cur_offset] = {mesh_id, tid};

            size_t a_idx = vertex_to_offset[mesh_id][triangle.a][face.fid];
            index_buffer.emplace_back(a_idx);

            size_t b_idx = vertex_to_offset[mesh_id][triangle.b][face.fid];
            index_buffer.emplace_back(b_idx);

            size_t c_idx = vertex_to_offset[mesh_id][triangle.c][face.fid];
            index_buffer.emplace_back(c_idx);
        }
    } else {
        // face already exist, modify data
        auto update_attr = [mesh, mesh_id, fid, this](VertexId vid) {
            VertexAttr attrs = vertex_attr_callback(mesh, vid, fid);
            size_t offset = vertex_to_offset[mesh_id][vid][fid];
            for (auto &attr : attrs) {
                _attr_buffers[attr.first][offset] = attr.second;
            }
        };
        std::unordered_set<VertexId> visited_vertices;
        for (auto &triangle : face.triangles) {
            if (!visited_vertices.count(triangle.a)) {
                visited_vertices.insert(triangle.a);
                update_attr(triangle.a);
            }
            if (!visited_vertices.count(triangle.b)) {
                visited_vertices.insert(triangle.b);
                update_attr(triangle.b);
            }
            if (!visited_vertices.count(triangle.c)) {
                visited_vertices.insert(triangle.c);
                update_attr(triangle.c);
            }
        }
    }
}

void FaceRenderGroup::removeFace(Geometry::SurfaceMesh *mesh, Geometry::FaceId fid) {
    if (surface_mesh_id.count(mesh)) {
        int mesh_id = surface_mesh_id[mesh];
        if (existed_face[mesh_id].count(fid)) {
            // get face vertex
            const IndexFace &face_info = mesh->face(fid);
            int tri_size = face_info.triangles.size();
            int total_tri_num = index_buffer.size() / 3;
            std::unordered_map<TriangleKey, size_t> face_triangle_offset;
            // record face vertex
            std::unordered_set<VertexId> visited_vertices;
            for (auto &triangle : face_info.triangles) {
                if (!visited_vertices.count(triangle.a)) {
                    visited_vertices.insert(triangle.a);
                }
                if (!visited_vertices.count(triangle.b)) {
                    visited_vertices.insert(triangle.b);
                }
                if (!visited_vertices.count(triangle.c)) {
                    visited_vertices.insert(triangle.c);
                }
                TriangleKey tid = triangle.triangleKey();
                face_triangle_offset[tid] = triangle_to_offset[mesh_id][tid];
            }

            int vertex_num = visited_vertices.size();
            for (auto &vid : visited_vertices) {
                size_t offset = vertex_to_offset[mesh_id][vid][fid];
                size_t last_offset = _attr_buffers.begin()->second.size() - 1;
                auto &last_info = offset_to_vertex[last_offset];

                if (offset != last_offset) {
                    // last offset will swap to offset
                    offset_to_vertex[offset] = last_info;
                    vertex_to_offset[mesh_id][last_info.vid][last_info.fid] = offset;
                    // change to new offset
                    for (auto &triangle : mesh->face(last_info.fid).triangles) {
                        size_t tri_offset = triangle_to_offset[mesh_id][triangle.triangleKey()];
                        for (int i = 0; i < 3; ++i) {
                            if (index_buffer[3 * tri_offset + i] == last_offset) {
                                index_buffer[3 * tri_offset + i] = offset;
                            }
                        }
                    }
                }

                for (auto &buffer : _attr_buffers) {
                    buffer.second.erase(offset);
                }
                vertex_to_offset[mesh_id][vid].erase(fid);
            }

            for (auto &face_triangle : face_triangle_offset) {
                size_t offset = face_triangle.second;
                TriangleKey &last_triangle_id = offset_to_triangle[total_tri_num - 1].second;
                if (offset != total_tri_num - 1) {
                    std::swap(index_buffer[3 * offset], index_buffer[3 * (total_tri_num - 1)]);
                    std::swap(index_buffer[3 * offset + 1], index_buffer[3 * (total_tri_num - 1) + 1]);
                    std::swap(index_buffer[3 * offset + 2], index_buffer[3 * (total_tri_num - 1) + 2]);

                    triangle_to_offset[mesh_id][last_triangle_id] = offset;
                }
                triangle_to_offset[mesh_id].erase(face_triangle.first);
                offset_to_triangle.erase(total_tri_num - 1);
            }
            index_buffer.resize(index_buffer.size() - tri_size * 3);

            existed_face[mesh_id].erase(fid);
        }
    }
}

void FaceRenderGroup::updateVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid) {
    if (surface_mesh_id.count(mesh)) {
        int mesh_id = surface_mesh_id[mesh];
        if (vertex_to_offset[mesh_id].count(vid)) {
            const IndexVertex &vertex = mesh->vertex(vid);
            for (auto &face_to_offset : vertex_to_offset[mesh_id][vid]) {
                auto fid = face_to_offset.first;
                size_t offset = face_to_offset.second;
                VertexAttr attrs = vertex_attr_callback(mesh, vid, fid);
                for (auto &attr : attrs) {
                    _attr_buffers[attr.first][offset] = attr.second;
                }
            }
        }
    }
}

void FaceRenderGroup::substitute(Geometry::SurfaceMesh *from, Geometry::SurfaceMesh *to) {
    if (surface_mesh_id.count(from)) {
        surface_mesh_id[to] = surface_mesh_id[from];
        surface_mesh_id.erase(from);
    }
}

VertexAttr FaceRenderGroup::getVertexAttr(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid, Geometry::FaceId fid) {
    VertexAttr attr;
    const IndexVertex &vertex = mesh->vertex(vid);
    attr.setAttr(VertexAttrTag::Position, vertex.position);
    if (!vertex.adj_attr.at(fid).normal.has_value()) {
        // infer normal according to position
        mesh->inferNormalFromPosition();
    }
    if (!vertex.adj_attr.at(fid).uvs.size()) {
        // default use (0, 0) as uv
        attr.setAttr(VertexAttrTag::UV1, Eigen::Vector2f::Zero());
    } else {
        attr.setAttr(VertexAttrTag::UV1, vertex.adj_attr.at(fid).uv(0));
    }
    attr.setAttr(VertexAttrTag::Normal, vertex.adj_attr.at(fid).normal.value());
    return attr;
}

void MaterialRenderGroup::addGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name) {
    if (mesh->isStaticMesh()) {
        static_group.addGroup(mesh, group_name);
    } else {
        dynamic_group[mesh].addGroup(mesh, group_name);
    }
}

void MaterialRenderGroup::removeGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name) {
    if (mesh->isStaticMesh()) {
        static_group.removeGroup(mesh, group_name);
    } else {
        dynamic_group[mesh].removeGroup(mesh, group_name);
    }
}

void MaterialRenderGroup::updateVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid,
                                       const std::string &group_name) {
    if (mesh->isStaticMesh()) {
        static_group.updateVertex(mesh, vid);
    } else {
        dynamic_group[mesh].updateVertex(mesh, vid);
    }
}

MeshManager::MeshManager() {}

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
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].material = group.second.material.sharedWrite();
            transparent_groups[id].transparency = 0;
            transparent_groups[id].addGroup(mesh, group.first);
        } else {
            opaque_groups[id].transparency = 0;
            opaque_groups[id].material = group.second.material.sharedWrite();
            opaque_groups[id].addGroup(mesh, group.first);
        }
    }
    meshes.insert(mesh);
    // connect event
    connect<VertexUpdate>(mesh, this, [mesh, this](const VertexUpdate &event) { updateVertex(mesh, event.id); });
    connect<TransformUpdate>(mesh, this, [mesh, this](const TransformUpdate &event) {
        for (auto &vert : mesh->index_vertices) {
            updateVertex(mesh, vert.first);
        }
    });
}

void MeshManager::removeSurfaceMesh(Geometry::SurfaceMesh *mesh) {
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].removeGroup(mesh, group.first);
        } else {
            opaque_groups[id].removeGroup(mesh, group.first);
        }
    }
    meshes.erase(mesh);
}

void MeshManager::updateVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid) {
    // update vertex
    for (auto &group : mesh->materialGroup()) {
        const Material *raw_mat = group.second.material.read();
        auto id = group.second.material.id().value();
        if (raw_mat->isTransparent()) {
            transparent_groups[id].updateVertex(mesh, vid, group.first);
        } else {
            opaque_groups[id].updateVertex(mesh, vid, group.first);
        }
    }
}

} // namespace Render
} // namespace Vernon