#include "surface_mesh.h"
#include "geometry/common/common.hpp"
#include "utils/format.hpp"

namespace vernon::geometry {

SurfaceMeshDescriptor::SurfaceMeshDescriptor(SurfaceMeshProxy *proxy) : proxy_(proxy) { topo_.setMonitor(&monitor_); }

SurfaceMeshDescriptor::SurfaceMeshDescriptor(const SurfaceMeshDescriptor &desc) { *this = desc; }

SurfaceMeshDescriptor::SurfaceMeshDescriptor(SurfaceMeshDescriptor &&desc) noexcept { *this = std::move(desc); }

SurfaceMeshDescriptor &SurfaceMeshDescriptor::operator=(const SurfaceMeshDescriptor &desc) {
    id_to_face_.clear();
    face_to_id_.clear();
    topo_.clear();
    for (const auto &vid : desc.vertexIndice()) {
        topo_.addVertex(vid);
    }
    for (const auto &[fid, face] : desc.id_to_face_) {
        BMeshFace *f = topo_.addFace(face->getBoundaryLoop());
        id_to_face_[fid] = f;
        face_to_id_[f] = fid;
    }
    topo_.setMonitor(&monitor_);
    return *this;
}

SurfaceMeshDescriptor &SurfaceMeshDescriptor::operator=(SurfaceMeshDescriptor &&desc) noexcept {
    topo_ = std::move(desc.topo_);
    face_to_id_ = std::move(desc.face_to_id_);
    id_to_face_ = std::move(desc.id_to_face_);
    topo_.setMonitor(&monitor_);
    return *this;
}

Eigen::Vector3f SurfaceMeshDescriptor::vertex(VertexId vid) const { return proxy_->vertex(vid); }

const std::unordered_set<VertexId> &SurfaceMeshDescriptor::vertexIndice() const { return proxy_->vertexIndice(); }

const IndexFace &SurfaceMeshDescriptor::indexFace(FaceId fid) const { return proxy_->indexFace(fid); }

const std::unordered_map<FaceId, const BMeshFace *> &SurfaceMeshDescriptor::faces() const { return id_to_face_; }

std::unordered_set<FaceId> SurfaceMeshDescriptor::adjacentFaceIndice(VertexId id) const {
    std::unordered_set<FaceId> fids;
    const BMeshVertex *vertex = topo_.vertex(id);
    for (const auto &node : vertex->disk_link.nodes()) {
        BMeshVertex *adj_v = node.first;
        const BMeshEdge *edge = topo_.edge(id, adj_v->vertex_id);
        if (edge->pe == nullptr) {
            continue;
        }
        for (auto const *pe : edge->pe->radialCircle()) {
            fids.insert(face_to_id_.at(pe->f));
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
    FaceId fid = proxy_->allocateFaceId();
    addFace(fid, ccw_vids, attrs, group_name);
    return fid;
}

void SurfaceMeshDescriptor::addFace(FaceId id, const std::vector<VertexId> &ccw_vids,
                                    const std::unordered_map<VertexId, VertexAttr> &attrs,
                                    const std::string &group_name) {
    if (id_to_face_.find(id) != id_to_face_.end()) {
        // avoid add duplicated face
        return;
    }
    // update topo
    BMeshFace *face = topo_.addFace(ccw_vids);
    id_to_face_[id] = face;
    face_to_id_[face] = id;
    // update face vertex attr
    proxy_->addFace(triangulate(id, ccw_vids), attrs, group_name);
}

void SurfaceMeshDescriptor::removeFace(FaceId id) {
    auto iter = id_to_face_.find(id);
    if (iter == id_to_face_.end()) {
        return;
    }
    monitor_.reset();
    topo_.removeFace(iter->second);
    // remove face in data
    proxy_->removeFace(id);
    // remove dangling vertices in data
    for (const auto &vertex : monitor_.killed_vertices) {
        proxy_->removeVertex(vertex);
    }
    // clean up
    face_to_id_.erase(iter->second);
    id_to_face_.erase(id);
}

void SurfaceMeshDescriptor::clear() {
    topo_.clear();
    face_to_id_.clear();
    id_to_face_.clear();
    proxy_->clear();
}

void SurfaceMeshDescriptor::contractPair(VertexId vid_keep, VertexId vid_kill, const Eigen::Vector3f &new_pos) {
    // calculate lerp t
    // new_pos = t * vertex_keep + (1 - t) * vertex_kill
    // new_pos = (vertex_keep - vertex_kill) * t + vertex_kill
    // t = (new_pos - vertex_kill) / (vertex_keep - vertex_kill)
    monitor_.reset();
    topo_.mergeVertices(vid_keep, vid_kill);
    // update data buffer
    std::unordered_set<std::string> group_names;
    for (const auto &killed_face : monitor_.killed_faces) {
        FaceId fid = face_to_id_[killed_face];
        for (auto &[name, group] : proxy_->meshGroups()) {
            if (group.face_index.count(fid)) {
                group_names.insert(name);
            }
        }
        proxy_->removeFace(face_to_id_[killed_face]);
        // clean up
        face_to_id_.erase(killed_face);
        id_to_face_.erase(fid);
    }
    if (group_names.size() > 1) {
        utils::println("warning: contract mutiple mesh groups faces");
    }
    std::cout << "group_names size=" << group_names.size() << std::endl;

    for (const auto &vertex : monitor_.killed_vertices) {
        std::cout << "killed vid=" << vertex << std::endl;
        proxy_->removeVertex(vertex);
    }
    // update vertex pos
    std::cout << "add vid=" << vid_keep << std::endl;
    proxy_->addVertex(vid_keep, new_pos);
    /// TODO: lerp other attrs

    for (const auto &face : monitor_.maked_faces) {
        FaceId fid = proxy_->allocateFaceId();
        face_to_id_[face] = fid;
        id_to_face_[fid] = face;
        std::cout << "maked fid=" << fid << std::endl;
        proxy_->addFace(triangulate(fid, face->getBoundaryLoop()), {}, *group_names.begin());
    }
}

SurfaceMesh::SurfaceMesh(std::string name)
    : ShapeTrait3f(std::move(name)), desc_(std::make_unique<SurfaceMeshDescriptor>(&proxy_)) {}

SurfaceMesh::SurfaceMesh(const SurfaceMesh &mesh) { *this = mesh; }

SurfaceMesh::SurfaceMesh(SurfaceMesh &&mesh) noexcept { *this = std::move(mesh); }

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

const SurfaceMeshDescriptor *SurfaceMesh::immutableDescriptor() const { return desc_.get(); }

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

IndexFace SurfaceMeshDescriptor::triangulate(FaceId id, const std::vector<VertexId> &boundry) {
    /// TODO: apply ear clip to triangulation,
    /// current impl only work for convex polygon
    IndexFace index_face;
    index_face.fid = id;
    index_face.boundry = boundry;
    Eigen::Vector3f face_normal(0, 0, 0);
    const auto &face_circle = boundry;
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
    return index_face;
}

void SurfaceMesh::buildCenter() {
    /// TODO: remove to other function
    center_.setZero();
    for (const auto &vid : vertexIndice()) {
        center_ += vertex(vid);
    }
    center_ /= vertexIndice().size();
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

// Return true if intersection. t_out is distance along ray (world units) if rayDir is normalized.
// u_out, v_out are barycentric coordinates.
bool rayTriangle(const Eigen::Vector3d &orig, const Eigen::Vector3d &dir, const Eigen::Vector3d &v0,
                 const Eigen::Vector3d &v1, const Eigen::Vector3d &v2, double &t_out, double &u_out, double &v_out) {
    // initialize outputs so they are never garbage
    t_out = std::numeric_limits<double>::quiet_NaN();
    u_out = std::numeric_limits<double>::quiet_NaN();
    v_out = std::numeric_limits<double>::quiet_NaN();

    const double EPS = 1e-12; // small tolerance; increase if your coords are tiny

    Eigen::Vector3d e1 = v1 - v0;
    Eigen::Vector3d e2 = v2 - v0;

    Eigen::Vector3d pvec = dir.cross(e2);
    double det = e1.dot(pvec);

    // If the determinant is near zero, the ray lies in the plane of the triangle or parallel.
    if (std::fabs(det) < EPS) {
        return false;
    }

    double invDet = 1.0 / det;

    Eigen::Vector3d tvec = orig - v0;
    double u = tvec.dot(pvec) * invDet;

    if (u < 0.0 || u > 1.0) {
        return false;
    }

    Eigen::Vector3d qvec = tvec.cross(e1);
    double v = dir.dot(qvec) * invDet;

    if (v < 0.0 || (u + v) > 1.0) {
        return false;
    }

    double t = e2.dot(qvec) * invDet;

    // discard hits behind origin or too close
    if (t <= 1e-9) {
        return false;
    }

    // assign outputs
    t_out = t;
    u_out = u;
    v_out = v;
    return true;
}

void SurfaceMesh::faceRayIntersection(FaceId fid, const Ray3f &ray, RayIntersectionf &intersection) const {
    GeoRayIntersection best;
    best.info = GeoRayIntersection::FaceInfo;
    best.t = std::numeric_limits<float>::max();
    const IndexFace &face = indexFace(fid);
    for (const auto &tri : face.triangles) {
        Eigen::Vector3d v0 = vertex(tri.a).cast<double>();
        Eigen::Vector3d v1 = vertex(tri.b).cast<double>();
        Eigen::Vector3d v2 = vertex(tri.c).cast<double>();

        Eigen::Vector3d o = ray.position().cast<double>();
        Eigen::Vector3d d = ray.direction().cast<double>();
        d.normalize(); // recommended if ray.direction isn't guaranteed normalized
        double t, u, v;
        if (!rayTriangle(o, d, v0, v1, v2, t, u, v)) {
            continue;
        }

        if (t < best.t) {
            best.is_hit = true;
            best.t = t;
            best.setFaceInfo(fid);
            best.mesh = const_cast<SurfaceMesh *>(this);
        }
    }
    static_cast<GeoRayIntersection &>(intersection) = best;
}

void SurfaceMesh::buildBVH() {
    bvh_.buildBVHTree(
        faceIndice().begin(), faceIndice().end(),
        [this](auto iter) {
            geometry::FaceId fid = *iter;
            utils::BVHPrimitive prim;
            const auto &face = indexFace(fid);
            prim.centroid.setZero();
            prim.handle = const_cast<IndexFace *>(&face);
            int vsize = 0;
            for (const auto &vid : face.vertexIndice()) {
                Eigen::Vector3f position = vertex(vid);
                prim.aabb.Union(position);
                prim.centroid += position;
                vsize += 1;
            }
            prim.centroid /= vsize;
            prim.ray_intersection = [fid, this](const Ray3f &ray, RayIntersectionf &intersection) {
                /// TODO: add ray intersection of face
                faceRayIntersection(fid, ray, intersection);
            };
            prim.region_selection = [face](const Frustum3f &region, ShapeRelationResult &relation,
                                           std::function<bool(ShapeRelation)> filter) {
                /// TODO: add region selection of face
            };
            return prim;
        },
        utils::BVHTree::HLBVH);
}

void SurfaceMesh::rayIntersection(const Ray3f &ray, RayIntersectionf &intersection) const {
    /// TODO: add impl
    GeoRayIntersection face_inter;
    face_inter.info = GeoRayIntersection::FaceInfo;
    bvh_.rayIntersect<GeoRayIntersection>(ray, face_inter);
    intersection.is_hit = face_inter.is_hit;
    intersection.t = face_inter.t;
    if (intersection.is_hit) {
        std::cout << "mesh=" << face_inter.mesh << std::endl;
        std::cout << "t=" << face_inter.t << std::endl;
        std::cout << "fid=" << face_inter.getFaceInfo().unwrap() << std::endl;
    }
    auto *inter = dynamic_cast<GeoRayIntersection *>(&intersection);
    if (face_inter.is_hit && inter != nullptr) {
        inter->mesh = face_inter.mesh;
        if (inter->info == GeoRayIntersection::FaceInfo) {
            inter->setFaceInfo(face_inter.getFaceInfo().unwrap());
            std::cout << "hit face id=" << inter->getFaceInfo().unwrap() << std::endl;
        } else if (inter->info == GeoRayIntersection::EdgeInfo) {
            inter->is_hit = false;
            inter->t = 0;
            inter->mesh = nullptr;
            if (face_inter.is_hit) {
                Eigen::Vector3f hit_pos = ray.position() + face_inter.t * ray.direction();
                float min_dist = std::numeric_limits<float>::max();
                std::pair<int, int> id{-1, -1};
                const IndexFace &face = indexFace(face_inter.getFaceInfo().unwrap());
                const auto &boundry = face.boundry;
                int vertex_size = boundry.size();
                for (int i = 0; i < vertex_size; ++i) {
                    int v1 = boundry[i];
                    int v2 = boundry[(i + 1) % vertex_size];
                    float dist = utils::pointDistanceToLineSegment(hit_pos, vertex(v1), vertex(v2));
                    if (dist < min_dist) {
                        min_dist = dist;
                        id = std::pair<int, int>(v1, v2);
                    }
                }
                // std::cout<<"neareast edge u="<<id.first<<",v="<<id.second<<std::endl;
                if (min_dist < 0.01f) {
                    inter->is_hit = true;
                    inter->t = face_inter.t;
                    inter->mesh = face_inter.mesh;
                    inter->setEdgeInfo(id.first, id.second);
                }
            }
        } else if (inter->info == GeoRayIntersection::VertexInfo) {
            inter->is_hit = false;
            inter->t = 0;
            inter->mesh = nullptr;
            if (face_inter.is_hit) {
                Eigen::Vector3f hit_pos = ray.position() + face_inter.t * ray.direction();
                float min_dist = std::numeric_limits<float>::max();
                VertexId id = -1;
                const IndexFace &face = indexFace(face_inter.getFaceInfo().unwrap());
                for (const auto &vid : face.vertexIndice()) {
                    float dist = (vertex(vid) - hit_pos).norm();
                    if (dist < min_dist) {
                        min_dist = dist;
                        id = vid;
                    }
                }
                // std::cout<<"neareast vertex="<<id<<std::endl;
                if (min_dist < 0.01f) {
                    inter->is_hit = true;
                    inter->t = face_inter.t;
                    inter->mesh = face_inter.mesh;
                    inter->setVertexInfo(id);
                }
            }
        }
    }
}

void SurfaceMesh::regionSelection(const Frustum3f &region, ShapeRelationResult &relation,
                                  std::function<bool(ShapeRelation)> filter) const {
    /// TODO: add impl
}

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
            attr.second.setAttr<f32>(smooth_normal_tag, normals[attr.first]);
        }
        proxy_.updateFaceVertexAttr(fid, std::move(attrs));
    }
    buildBVH();
}

void NonDeformableMesh::build() {
    // cannot been modfied after build
    desc_.reset();
}

void DeformableMesh::updateFaceVertexAttr(FaceId fid, VertexId vid, const VertexAttr &attr) {
    proxy_.updateFaceVertexAttr(fid, vid, attr);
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

void EditableMesh::contractPair(VertexId vid_keep, VertexId vid_kill, const Eigen::Vector3f &new_pos) {
    desc_->contractPair(vid_keep, vid_kill, new_pos);
}

} // namespace vernon::geometry