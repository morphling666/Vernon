#include "surface_mesh.h"
#include "logger/logger.h"
#include "macro.h"
#include "utils/kdtree.h"
#include "utils/parallel.h"

namespace vernon {
namespace geometry {

MeshMaterialGroup::MeshMaterialGroup() {
    // default material
    material = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
}
//         |       shader 1 require        |
//         |   shader 0 require   |
// mesh 0: position: [], normal: [], uv0: []
// mesh 1: position: [], normal: []
// mesh 2: position: [], normal: [], uv0: [], uv1: []
// bind buffer data:
// prepass -> LOD0 mesh 0, LOD1 mesh 1, LOD1 mesh2

SurfaceMesh::SurfaceMesh(std::string name) : Primitive(std::move(name)), proxy_(this) { bindEvents(); }

SurfaceMesh::SurfaceMesh(const SurfaceMesh &mesh) : proxy_(this) {
    *this = mesh;
    bindEvents();
}

SurfaceMesh &SurfaceMesh::operator=(const SurfaceMesh &mesh) {
    clear();
    Primitive::operator=(mesh);

    for (auto &vid : mesh.vertexIndice()) {
        addVertex(vid, mesh.vertex(vid));
    }
    for (auto &group : mesh.material_group) {
        applyMaterial(group.second.material, group.first);
        setSmoothLevel(group.second.smooth_level, group.first);
        for (auto &face_id : group.second.face_index) {
            // fill attrs
            std::vector<VertexId> ccw_vids;
            std::unordered_map<VertexId, VertexAttr> attrs;
            const BMeshFace *f = mesh.mesh_topo.face(face_id);
            /// TODO: consider face has holes, now we only use one boundry case
            for (auto &loop : f->loops) {
                std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
                for (size_t i = 0; i < face_circle.size(); ++i) {
                    VertexId vid = face_circle[i]->v->vertex_id;
                    ccw_vids.emplace_back(vid);
                    attrs[vid] = mesh.proxy_.faceVertexAttr(face_id, vid);
                }
            }
            addFace(face_id, ccw_vids, attrs, group.first);
        }
    }
    return *this;
}

SurfaceMesh::SurfaceMesh(SurfaceMesh &&mesh) noexcept : proxy_(this) {
    *this = std::move(mesh);
    bindEvents();
}

SurfaceMesh &SurfaceMesh::operator=(SurfaceMesh &&mesh) noexcept {
    Primitive::operator=(std::move(mesh));

    vertex_id_manager = std::move(mesh.vertex_id_manager);
    face_id_manager = std::move(mesh.face_id_manager);

    center_ = std::move(mesh.center_);

    index_faces = std::move(mesh.index_faces);

    material_group = std::move(mesh.material_group);

    mesh_topo = std::move(mesh.mesh_topo);

    bvh = std::move(mesh.bvh);

    proxy_ = std::move(mesh.proxy_);

    return *this;
}

VertexId SurfaceMesh::addVertex(Eigen::Vector3f position) {
    VertexId id = vertex_id_manager.allocateID();
    addVertex(id, std::move(position));
    return id;
}

void SurfaceMesh::addVertex(VertexId id, Eigen::Vector3f position) {
    size_t vertex_num = vertexNum();
    if (vertex_id_manager.usedIds().count(id)) {
        // update center
        center_ = (center_ * vertex_num - vertex(id) + position) / vertex_num;
        // already exist, update position
        proxy_.addVertex(id, position);
        // rebuild bounds
        buildBounds();
        // update vertex event
        emit(VertexUpdate{id, false});
    } else {
        vertex_id_manager.allocateID(id);
        mesh_topo.addVertex(id);
        // update center
        center_ = (center_ * vertex_num + position) / (vertex_num + 1);
        proxy_.addVertex(id, position);
        // update bounds
        bounds_.get<AxisAlignedBound3f>()->Union(position);
        bounds_.get<SphereBound3f>()->Union(position);
        // add vertex event;
        emit(VertexUpdate{id, true});
    }
}

void SurfaceMesh::addManager(SurfaceMeshManagerTrait *manager) { proxy_.addManager(manager); }

void SurfaceMesh::removeManager(SurfaceMeshManagerTrait *manager) { proxy_.removeManager(manager); }

std::unordered_set<FaceId> SurfaceMesh::adjacentFaceIndice(VertexId id) const { return proxy_.adjacentFaceIndice(id); }

FaceId SurfaceMesh::addFace(const std::vector<VertexId> &ccw_vids, std::unordered_map<VertexId, VertexAttr> attrs,
                            const std::string &group_name) {
    FaceId id = face_id_manager.allocateID();
    addFace(id, ccw_vids, attrs, group_name);
    return id;
}

void SurfaceMesh::addFace(FaceId id, const std::vector<VertexId> &ccw_vids,
                          std::unordered_map<VertexId, VertexAttr> attrs, const std::string &group_name) {
    if (!face_id_manager.usedIds().count(id)) {
        face_id_manager.allocateID(id);
        mesh_topo.addFace(id, ccw_vids);
    } else {
        // if exist, remove old face data first
        removeFace(id);
        mesh_topo.addFace(id, ccw_vids);
    }
    material_group[group_name].face_index.insert(id);
    triangulate(id);
    // std::cout << "fid=" << id << std::endl;
    // for (auto &tri : index_faces[id].triangles) {
    //     std::cout << "tri a=" << tri.a << std::endl;
    //     std::cout << "tri b=" << tri.b << std::endl;
    //     std::cout << "tri c=" << tri.c << std::endl;
    // }
    // set face attr, position/normal/us2 attrs must be hold
    if (!attrs.size()) {
        for (auto &vid : index_faces[id].vertexIndice()) {
            attrs[vid] = VertexAttr();
        }
    }
    auto pos_tag = VertexAttrTag{VertexAttrTag::Position};
    auto normal_tag = VertexAttrTag{VertexAttrTag::Normal};
    auto uv2_tag = VertexAttrTag{VertexAttrTag::UV2};
    for (auto &attr : attrs) {
        if (!attr.second.hasAttr(pos_tag)) {
            attr.second.setAttr(pos_tag, vertex(attr.first));
        }
        if (!attr.second.hasAttr(normal_tag)) {
            // avg normal
            // Eigen::Vector3f normal(0, 0, 0);
            // int adj_face_num = 0;
            // for (auto &fid : adjacentFaceIndice(attr.first)) {
            //     normal += index_faces[fid].normal;
            //     ++adj_face_num;
            // }
            // normal += index_faces[id].normal;
            // attr.second.setAttr(normal_tag, (normal / adj_face_num).normalized());
            // use flatten normal default
            attr.second.setAttr(normal_tag, index_faces[id].normal);
        }
        if (!attr.second.hasAttr(uv2_tag)) {
            // use (0,0) as default
            attr.second.setAttr(uv2_tag, Eigen::Vector2f::Zero());
        }
    }
    proxy_.addFace(index_faces[id], attrs);
}

void SurfaceMesh::removeFace(FaceId id) {
    auto result = mesh_topo.removeFace(id);
    if (result.is_ok()) {
        face_id_manager.deallocateID(id);
        // erase face vertex attr
        proxy_.removeFace(index_faces[id]);

        // if vertex is deleted, erase vertex
        for (auto &vid : result.unwrap()) {
            vertex_id_manager.deallocateID(vid);
            // index_vertices.erase(vid);
            proxy_.removeVertex(vid);
        }
        index_faces.erase(id);
    }
}

void SurfaceMesh::applyMaterial(const render::MaterialCOW &material) {
    for (auto &group : material_group) {
        applyMaterial(material, group.first);
    }
}

void SurfaceMesh::applyMaterial(const render::MaterialCOW &material, const std::string &group_name) {
    material_group[group_name].material = material;
    /// TODO: emit material change event
    emit(MaterialChange{material});
}

void SurfaceMesh::buildBVH() {
    if (bvh)
        bvh->clear();
    else
        bvh = std::make_unique<utils::BVHTree>();
    bvh->buildBVHTree(
        index_faces.begin(), index_faces.end(),
        [this](auto it) {
            utils::BVHPrimitive prim;
            IndexFace &face = it->second;
            prim.centroid.setZero();
            int vsize = 0;
            for (auto &vid : face.vertexIndice()) {
                Eigen::Vector3f position = vertex(vid);
                prim.aabb.Union(position);
                prim.centroid += position;
                vsize += 1;
            }
            prim.centroid /= vsize;
            prim.ray_intersection = [face](const geometry::Ray3f &ray, geometry::RayIntersectionf &intersection) {
                /// TODO: add ray intersection of face
            };
            prim.region_selection = [face](geometry::Frustum3f &region, geometry::ShapeRelationResult &relation,
                                           std::function<bool(geometry::ShapeRelation)> filter) {
                /// TODO: add region selection of face
            };
            return prim;
        },
        utils::BVHTree::HLBVH);
}

void SurfaceMesh::buildBounds() {
    // build bounds with iterator
    bounds_.get<AxisAlignedBound3f>()->buildBound(vertexIndice().begin(), vertexIndice().end(),
                                                  [this](auto &it) { return vertex(*it); });
    bounds_.get<SphereBound3f>()->buildBound(vertexIndice().begin(), vertexIndice().end(),
                                             [this](auto &it) { return vertex(*it); });
}

Eigen::Vector3f SurfaceMesh::vertex(geometry::VertexId vid) const { return proxy_.vertex(vid); }

const std::unordered_set<VertexId> &SurfaceMesh::vertexIndice() const { return vertex_id_manager.usedIds(); }

VertexAttr SurfaceMesh::faceVertexAttr(FaceId fid, VertexId vid) const { return proxy_.faceVertexAttr(fid, vid); }

void SurfaceMesh::updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                       const Eigen::VectorXf &data) {
    proxy_.updateFaceVertexAttr(tag, fid, vid, data);
}

void SurfaceMesh::triangulate(FaceId id) {
    const BMeshFace *f = mesh_topo.face(id);
    assert(f != nullptr && f->vertex_count >= 3);
    /// TODO: apply ear clip to triangulation,
    /// current impl only work for convex polygon
    index_faces[id].fid = id;
    Eigen::Vector3f face_normal(0, 0, 0);
    for (auto &loop : f->loops) {
        std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
        VertexId v0 = face_circle[0]->v->vertex_id;
        Eigen::Vector3f pos_0 = vertex(v0);
        for (size_t i = 1; i < face_circle.size() - 1; ++i) {
            VertexId v1 = face_circle[i]->v->vertex_id;
            VertexId v2 = face_circle[(i + 1) % face_circle.size()]->v->vertex_id;

            Eigen::Vector3f pos_1 = vertex(v1);
            Eigen::Vector3f pos_2 = vertex(v2);
            Eigen::Vector3f e1 = pos_1 - pos_0;
            Eigen::Vector3f e2 = pos_2 - pos_1;
            index_faces[id].triangles.emplace_back(IndexTriangle{v0, v1, v2, e1.cross(e2).normalized()});
            face_normal += index_faces[id].triangles.back().normal;
        }
    }
    index_faces[id].normal = (face_normal / index_faces[id].triangles.size()).normalized();
}

const IndexFace &SurfaceMesh::face(FaceId id) const { return index_faces.at(id); }

const std::unordered_map<FaceId, IndexFace> &SurfaceMesh::faces() const { return index_faces; }

void SurfaceMesh::inferNormalFromPosition(bool flatten) {
    VertexAttrTag normal_tag{VertexAttrTag::Normal};
    for (auto &vid : vertexIndice()) {
        Eigen::Vector3f normal(0, 0, 0);
        int adj_face_num = 0;
        auto adj_faces = adjacentFaceIndice(vid);
        for (auto &fid : adj_faces) {
            // flatten normal
            if (flatten) {
                // flatten mode directly use face normal
                proxy_.updateFaceVertexAttr(normal_tag, fid, vid, index_faces[fid].normal);
            }
            normal += index_faces[fid].normal;
            ++adj_face_num;
        }
        if (adj_face_num)
            normal = (normal / adj_face_num).normalized();
        if (!flatten) {
            // use average normal of adjacent faces
            for (auto &fid : adj_faces) {
                proxy_.updateFaceVertexAttr(normal_tag, fid, vid, normal);
            }
        }
    }
}

void SurfaceMesh::bindEvents() {
    // bind events
    addEventHandler<TransformUpdate>([this](const TransformUpdate &event) {
        // update bounds
        buildBounds();
        // update center
        center_.setZero();
        for (auto &vert : mesh_topo.vertices()) {
            center_ += vertex(vert->vertex_id);
        }
        center_ /= vertexNum();
        // update bvh, but it's too heavy, disable now
    });
}

void SurfaceMesh::updateNormalFromTransform(const Eigen::Matrix4f &trs) {
    Eigen::Matrix3f normal_transform = trs.block<3, 3>(0, 0).inverse().transpose();
    // update face normal
    for (auto &face : index_faces) {
        face.second.normal = (normal_transform * face.second.normal).normalized();
    }
    // update vertex normal
    for (auto &vid : vertexIndice()) {
        auto adj_faces = adjacentFaceIndice(vid);
        VertexAttrTag normal_tag{VertexAttrTag::Normal};
        for (auto &fid : adj_faces) {
            if (!proxy_.hasAttr(normal_tag)) {
                // if no normal data, calculate normal from position
                inferNormalFromPosition();
                return;
            }
            Eigen::Vector3f normal = proxy_.faceVertexAttr(normal_tag, fid, vid);
            proxy_.updateFaceVertexAttr(normal_tag, fid, vid, (normal_transform * normal).normalized());
        }
    }
}

Eigen::Matrix4f SurfaceMesh::model() const {
    return frame_.getWorldTransform() * rest_frame_.getWorldTransform().inverse();
}

bool SurfaceMesh::isStaticMesh() const { return model().isIdentity(); }

void SurfaceMesh::frameUpdate() { proxy_.updateTransform(model()); }

void SurfaceMesh::chasingFrame(const utils::Frame3f &from_frame, const utils::Frame3f &to_frame) {
    Eigen::Matrix4f model = to_frame.getWorldTransform() * from_frame.getWorldTransform().inverse();
    for (auto &vert : mesh_topo.vertices()) {
        auto pos = vertex(vert->vertex_id);
        Eigen::Vector4f tmp_pos(pos.x(), pos.y(), pos.z(), 1.0);
        addVertex(vert->vertex_id, (model * tmp_pos).head<3>());
    }
    updateNormalFromTransform(model);
    /// TODO: update normal data
    emit(TransformUpdate{});
}

void SurfaceMesh::translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) {
    Eigen::Vector3f world_offset = ref_frame.mapFromLocalToWorldVector(offset);
    for (auto &vert : mesh_topo.vertices()) {
        // change position
        addVertex(vert->vertex_id, vertex(vert->vertex_id) + world_offset);
    }
    // Parallel::parallelFor(0, mesh_topo.vertices().size(), [&](size_t i) {
    //     // change normal
    //     auto &vert = mesh_topo.vertices()[i];
    //     index_vertices[vert->vertex_id].position += world_offset;
    // });
    emit(TransformUpdate{});
}

void SurfaceMesh::scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) {
    for (auto &vert : mesh_topo.vertices()) {
        auto pos = vertex(vert->vertex_id);
        Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos).cwiseProduct(scale_factor);
        addVertex(vert->vertex_id, ref_frame.mapFromLocalToWorldPosition(local_pos));
    }
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    model.block<3, 3>(0, 0) = ref_frame.getWorldRotation().transpose();
    model(0, 0) = model(0, 0) * scale_factor(0);
    model(1, 1) = model(1, 1) * scale_factor(1);
    model(2, 2) = model(2, 2) * scale_factor(2);
    updateNormalFromTransform(model);
    // Parallel::parallelFor(0, mesh_topo.vertices().size(), [&](size_t i) {
    //     // change normal
    //     auto &vert = mesh_topo.vertices()[i];
    //     auto &pos = index_vertices[vert->vertex_id].position;
    //     Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos).cwiseProduct(scale_factor);
    //     index_vertices[vert->vertex_id].position = ref_frame.mapFromLocalToWorldPosition(local_pos);
    // });
    emit(TransformUpdate{});
}

void SurfaceMesh::rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) {
    for (auto &vert : mesh_topo.vertices()) {
        // auto &pos = index_vertices[vert->vertex_id].position;
        // Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
        // local_pos = rotation * local_pos;
        // index_vertices[vert->vertex_id].position = ref_frame.mapFromLocalToWorldPosition(local_pos);
        auto pos = vertex(vert->vertex_id);
        Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
        local_pos = rotation * local_pos;
        addVertex(vert->vertex_id, ref_frame.mapFromLocalToWorldPosition(local_pos));
    }
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    model.block<3, 3>(0, 0) = rotation;
    updateNormalFromTransform(model);
    // Parallel::parallelFor(0, mesh_topo.vertices().size(), [&](size_t i) {
    //     auto &vert = mesh_topo.vertices()[i];
    //     auto &pos = index_vertices[vert->vertex_id].position;
    //     Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
    //     local_pos = rotation * local_pos;
    //     index_vertices[vert->vertex_id].position = ref_frame.mapFromLocalToWorldPosition(local_pos);
    // });
    emit(TransformUpdate{});
}

void SurfaceMesh::homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) {
    for (auto &vert : mesh_topo.vertices()) {
        // auto &pos = index_vertices[vert->vertex_id].position;
        // Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
        // Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
        // tmp_pos = trans * tmp_pos;
        // index_vertices[vert->vertex_id].position = ref_frame.mapFromLocalToWorldPosition(tmp_pos.head<3>());
        auto pos = vertex(vert->vertex_id);
        Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
        Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
        tmp_pos = trans * tmp_pos;
        addVertex(vert->vertex_id, ref_frame.mapFromLocalToWorldPosition(tmp_pos.head<3>()));
    }
    updateNormalFromTransform(trans);
    // Parallel::parallelFor(0, mesh_topo.vertices().size(), [&](size_t i) {
    //     auto &vert = mesh_topo.vertices()[i];
    //     auto &pos = index_vertices[vert->vertex_id].position;
    //     Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(pos);
    //     Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
    //     tmp_pos = trans * tmp_pos;
    //     index_vertices[vert->vertex_id].position = ref_frame.mapFromLocalToWorldPosition(tmp_pos.head<3>());
    // });
    emit(TransformUpdate{});
}

void SurfaceMesh::clear() {
    index_faces.clear();
    mesh_topo.clear();
    vertex_id_manager.clear();
    face_id_manager.clear();
    index_faces.clear();
    material_group.clear();
    proxy_.clear();
}

SurfaceMesh::~SurfaceMesh() { proxy_.destroy(); }

} // namespace geometry
} // namespace vernon
