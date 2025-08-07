#include "surface_mesh.h"
#include "geometry/common/common.hpp"

namespace vernon::geometry {

SurfaceMeshDescriptor::SurfaceMeshDescriptor(const SurfaceMeshDescriptor &desc) { *this = desc; }

SurfaceMeshDescriptor::SurfaceMeshDescriptor(SurfaceMeshDescriptor &&desc) noexcept { *this = std::move(desc); }

SurfaceMeshDescriptor &SurfaceMeshDescriptor::operator=(const SurfaceMeshDescriptor &desc) {
    topo_ = desc.topo_;
    return *this;
}

SurfaceMeshDescriptor &SurfaceMeshDescriptor::operator=(SurfaceMeshDescriptor &&desc) noexcept {
    topo_ = std::move(desc.topo_);
    return *this;
}

std::unordered_set<FaceId> SurfaceMeshDescriptor::adjacentFaceIndice(VertexId id) const {
    std::unordered_set<FaceId> fids;
    const BMeshVertex *vertex = topo_.vertex(id);
    for (const auto &node : vertex->disk_link.nodes()) {
        std::unordered_set<BMeshVertex *> visited;
        BMeshVertex *adj_v = node.first;
        for (auto const *pe : topo_.edge(id, adj_v->vertex_id)->pe->radialCircle()) {
            fids.insert(pe->f->face_id);
        }
    }
    return fids;
}

VertexId SurfaceMeshDescriptor::addVertex(const Eigen::Vector3f &position) {
    VertexId vid = proxy_->addVertex(position);
    addVertex(vid, position);
    return vid;
}

void SurfaceMeshDescriptor::addVertex(VertexId vid, const Eigen::Vector3f &position) {
    topo_.addVertex(vid);
    proxy_->addVertex(vid, position);
}

FaceId SurfaceMeshDescriptor::addFace(const std::vector<VertexId> &ccw_vids,
                                      const std::unordered_map<VertexId, VertexAttr> &attrs,
                                      const std::string &group_name) {
    FaceId fid = proxy_->addFace();
    addFace(fid, ccw_vids, attrs, group_name);
    return fid;
}

void SurfaceMeshDescriptor::addFace(FaceId id, const std::vector<VertexId> &ccw_vids,
                                    const std::unordered_map<VertexId, VertexAttr> &attrs,
                                    const std::string &group_name) {
    if (proxy_->indexFaces().count(id)) {
        removeFace(id);
        addFace(id, ccw_vids, attrs, group_name);
    } else {
        // allocate face id
        proxy_->addFace(id);
        // add topo
        topo_.addFace(id, ccw_vids);
        // add record in mesh group
        std::vector<std::vector<VertexId>> boundries(1, ccw_vids);
        triangulate(id, boundries);
        // update cache
        proxy_->addFace(proxy_->indexFace(id), attrs, group_name);
    }
}

void SurfaceMeshDescriptor::removeFace(FaceId id) {
    auto result = topo_.removeFace(id);
    if (result.is_ok()) {
        proxy_->removeFace(id);
        // face_id_manager_.deallocateID(id);
        // // erase face vertex attr
        // faces_data_.erase(id);
        // if vertex is deleted, erase vertex
        for (const auto &vid : result.unwrap()) {
            proxy_->removeVertex(vid);
            // vertex_id_manager_.deallocateID(vid);
            // positions_.erase(vid);
            // // remove in mesh group
            // for (auto &group : mesh_groups_) {
            //     group.second.vertex_index.erase(vid);
            // }
        }
        // // remove in mesh group
        // for (auto &group : mesh_groups_) {
        //     group.second.face_index.erase(id);
        // }
    }
}

void SurfaceMeshDescriptor::clear() {
    topo_.clear();
    proxy_->clear();
}

SurfaceMesh::SurfaceMesh(std::string name)
    : ShapeTrait3f(std::move(name)), proxy_(this), desc_(std::make_unique<SurfaceMeshDescriptor>(&proxy_)) {}

SurfaceMesh::SurfaceMesh(const SurfaceMesh &mesh) : proxy_(this) { *this = mesh; }

SurfaceMesh::SurfaceMesh(SurfaceMesh &&mesh) noexcept : proxy_(this) { *this = std::move(mesh); }

SurfaceMesh &SurfaceMesh::operator=(const SurfaceMesh &mesh) {
    ShapeTrait3f::operator=(mesh);
    if (!desc_ && mesh.desc_) {
        desc_ = std::make_unique<SurfaceMeshDescriptor>(&proxy_);
    }
    if (mesh.desc_) {
        // copy when both descriptors exist
        *desc_ = *mesh.desc_;
    }
    proxy_ = mesh.proxy_;

    center_ = mesh.center_;

    return *this;
}

SurfaceMesh &SurfaceMesh::operator=(SurfaceMesh &&mesh) noexcept {
    ShapeTrait3f::operator=(std::move(mesh));
    if (!desc_ && mesh.desc_) {
        desc_ = std::make_unique<SurfaceMeshDescriptor>(&proxy_);
    }
    if (mesh.desc_) {
        // copy when both descriptors exist
        *desc_ = std::move(*mesh.desc_);
    }
    proxy_ = std::move(mesh.proxy_);

    center_ = std::move(mesh.center_);

    return *this;
}

const SurfaceMeshDescriptor *SurfaceMesh::getDescriptor() const { return desc_.get(); }

Eigen::Vector3f SurfaceMesh::calcNormal(VertexId vid) const {
    Eigen::Vector3f normal(0, 0, 0);
    float area = 0;
    for (const auto &fid : desc_->adjacentFaceIndice(vid)) {
        const IndexFace &index_face = proxy_.indexFace(fid);
        float face_area = index_face.area();
        normal += index_face.normal() * face_area;
        area += face_area;
    }
    return (normal / area).normalized();
}

std::unordered_map<VertexId, Eigen::Vector3f> SurfaceMesh::calcNormals() const {
    std::unordered_map<VertexId, Eigen::Vector3f> normals;
    for (const auto &vid : proxy_.vertexIndice()) {
        normals[vid] = calcNormal(vid);
    }
    return normals;
}

Eigen::Vector3f SurfaceMesh::vertex(VertexId vid) const { return proxy_.vertex(vid); }

void SurfaceMeshDescriptor::triangulate(FaceId id, const std::vector<std::vector<VertexId>> &boundries) {
    /// TODO: apply ear clip to triangulation,
    /// current impl only work for convex polygon
    IndexFace &index_face = proxy_->indexFace(id);
    index_face.fid = id;
    Eigen::Vector3f face_normal(0, 0, 0);
    const auto &face_circle = boundries[0];
    VertexId v0 = face_circle[0];
    Eigen::Vector3f pos_0 = proxy_->vertex(v0);
    float face_area = 0;
    for (size_t i = 1; i < face_circle.size() - 1; ++i) {
        VertexId v1 = face_circle[i];
        VertexId v2 = face_circle[(i + 1) % face_circle.size()];
        Eigen::Vector3f pos_1 = proxy_->vertex(v1);
        Eigen::Vector3f pos_2 = proxy_->vertex(v2);
        Triangle3f triangle(pos_0, pos_1, pos_2);
        index_face.triangles.emplace_back(IndexTriangle{v0, v1, v2, triangle.area(), triangle.normal()});
    }
}

void SurfaceMesh::buildBounds() {
    // build bounds with iterator
    bounds_.get<AxisAlignedBound3f>()->buildBound(vertexIndice().begin(), vertexIndice().end(),
                                                  [this](auto &it) { return vertex(*it); });
    bounds_.get<SphereBound3f>()->buildBound(vertexIndice().begin(), vertexIndice().end(),
                                             [this](auto &it) { return vertex(*it); });
}

VertexAttr SurfaceMesh::faceVertexAttr(FaceId fid, VertexId vid) const { return proxy_.faceVertexAttr(fid, vid); }

std::unordered_map<VertexId, VertexAttr> SurfaceMesh::faceVertexAttr(FaceId fid) const {
    return proxy_.faceVertexAttr(fid);
}

const geometry::SurfaceMeshAttrBuffer &SurfaceMesh::attributeBuffer(const std::string &group_name) const {
    return proxy_.attributeBuffer(group_name);
}

void SurfaceMesh::clear() {
    desc_->clear();
    proxy_.clear();
}

void SurfaceMesh::bindEvents() {}

SurfaceMeshDescriptor *NonDeformableMesh::getDescriptor() { return desc_.get(); }

NonDeformableMesh::NonDeformableMesh(std::string name) : SurfaceMesh(std::move(name)) {}

NonDeformableMesh::NonDeformableMesh(const NonDeformableMesh &mesh) noexcept : SurfaceMesh(mesh) {}

NonDeformableMesh::NonDeformableMesh(NonDeformableMesh &&mesh) noexcept : SurfaceMesh(std::move(mesh)) {}

NonDeformableMesh &NonDeformableMesh::operator=(const NonDeformableMesh &mesh) noexcept {
    SurfaceMesh::operator=(mesh);
    return *this;
}

NonDeformableMesh &NonDeformableMesh::operator=(NonDeformableMesh &&mesh) noexcept {
    SurfaceMesh::operator=(std::move(mesh));
    return *this;
}

void NonDeformableMesh::commitDescriptor() {
    // calculate center
    center_.setZero();
    for (const auto &vid : vertexIndice()) {
        center_ += vertex(vid);
    }
    center_ /= vertexIndice().size();
    // build bounds
    buildBounds();
    // infer vertex normal from adjacent face
    std::unordered_map<VertexId, Eigen::Vector3f> normals = calcNormals();

    for (const auto &fid : proxy_.faceIndice()) {
        auto attrs = proxy_.faceVertexAttr(fid);
        auto smooth_normal_tag = VertexAttrTag{VertexAttrTag::Normal};
        for (auto &attr : attrs) {
            // modify smooth tag only, need not to update other tag
            attr.second.setAttr(smooth_normal_tag, normals[attr.first]);
        }
        proxy_.updateFaceVertexAttr(fid, std::move(attrs));
    }
}

void NonDeformableMesh::build() {
    // cannot been modfied after build
    desc_.reset();
}

void DeformableMesh::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                          const Eigen::VectorXf &data) {
    proxy_.updateFaceVertexAttr(tag, fid, vid, data);
}

void DeformableMesh::updatePosition(VertexId vid, const Eigen::Vector3f &pos) { proxy_.addVertex(vid, pos); }

void DeformableMesh::updateNormalFromTransform(const Eigen::Matrix4f &trs) { proxy_.updateNormalFromTransform(trs); }

/// \brief add vertex
VertexId EditableMesh::addVertex(const Eigen::Vector3f &position) {
    VertexId id = desc_->addVertex(position);
    return id;
}

void EditableMesh::addVertex(VertexId id, const Eigen::Vector3f &position) { desc_->addVertex(id, position); }

FaceId EditableMesh::addFace(const std::vector<VertexId> &ccw_vids,
                             const std::unordered_map<VertexId, VertexAttr> &attrs, const std::string &group_name) {
    FaceId fid = desc_->addFace(ccw_vids, attrs, group_name);
    return fid;
}
void EditableMesh::addFace(FaceId id, const std::vector<VertexId> &ccw_vids,
                           const std::unordered_map<VertexId, VertexAttr> &attrs, const std::string &group_name) {
    desc_->addFace(id, ccw_vids, attrs, group_name);
}

void EditableMesh::removeFace(FaceId id) { desc_->removeFace(id); }

} // namespace vernon::geometry