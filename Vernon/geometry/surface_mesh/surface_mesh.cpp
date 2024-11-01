#include "surface_mesh.h"
// #include "geometry/algorithm/marching_cubes.h"
#include "logger/logger.h"
#include "macro.h"
// #include "mesh_loader.h"
// #include "render/mesh_render_pass.h"
// #include "scene/assets.h"
#include "utils/kdtree.h"

#include <fstream>

namespace Vernon {
namespace Geometry {

//         |       shader 1 require        |
//         |   shader 0 require   |
// mesh 0: position: [], normal: [], uv0: []
// mesh 1: position: [], normal: []
// mesh 2: position: [], normal: [], uv0: [], uv1: []
// bind buffer data:
// prepass -> LOD0 mesh 0, LOD1 mesh 1, LOD1 mesh2

SurfaceMesh::SurfaceMesh(std::string name) : Primitive(std::move(name)), _static_mesh(true) {}

VertexId SurfaceMesh::addVertex(const Eigen::Vector3f &position) {
    VertexId id = vertex_id_manager.allocateID();
    addVertex(id, position);
    return id;
}

void SurfaceMesh::addVertex(VertexId id, const Eigen::Vector3f &position) {
    vertex_id_manager.allocateID(id);
    VertexAttrPool::setVertexAttr(this, id, Position, position);
    mesh_topo.addVertex(id);
}

FaceId SurfaceMesh::addFace(const std::vector<VertexId> &vertex_indices, std::string group_name) {
    FaceId id = face_id_manager.allocateID();
    addFace(id, vertex_indices, std::move(group_name));
    return id;
}

void SurfaceMesh::addFace(FaceId id, const std::vector<VertexId> &vertex_indices, std::string group_name) {
    face_id_manager.allocateID(id);
    mesh_topo.addFace(id, vertex_indices);
    material_group[std::move(group_name)].face_indices.insert(id);
}

void SurfaceMesh::removeFace(FaceId id) {
    face_id_manager.deallocateID(id);
    mesh_topo.removeFace(id);
}

void SurfaceMesh::setVertexTextureCoord(VertexId id, const Eigen::VectorXf &uv, int slot_id) {
    VertexAttrPool::setVertexAttr(this, id, static_cast<VertexAttrTag>(UV0 + slot_id), uv);
}

void SurfaceMesh::setVertexPosition(VertexId id, const Eigen::Vector3f &position) {
    VertexAttrPool::setVertexAttr(this, id, Position, position);
}

void SurfaceMesh::setVertexNormal(VertexId id, const Eigen::Vector3f &normal) {
    VertexAttrPool::setVertexAttr(this, id, Normal, normal);
}

void SurfaceMesh::buildBVH() {}

void SurfaceMesh::buildBounds() {}

void SurfaceMesh::translateInRefFrameImpl(const Eigen::Vector3f &offset, const Utils::Frame3f &ref_frame) {
    _model = Utils::translate(_model, ref_frame.mapFromLocalToWorldVector(offset));
}

void SurfaceMesh::scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const Utils::Frame3f &ref_frame) {
    Eigen::Matrix4f orient(Eigen::Matrix4f::Identity());
    orient.block(0, 0, 3, 3) = ref_frame.getWorldRotation();
    _model = Utils::translate<float>(_model, -ref_frame.origin());
    // model = orient * scale * orient.transpose() * _model
    _model = Utils::scale<float>(orient.transpose() * _model, scale_factor);
    _model = orient * _model;
}

void SurfaceMesh::rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const Utils::Frame3f &ref_frame) {
    Eigen::Matrix4f orient(Eigen::Matrix4f::Identity());
    orient.block(0, 0, 3, 3) = ref_frame.getWorldRotation();
    _model = Utils::translate<float>(_model, -ref_frame.origin());
    // model = rot * rotation * rot.transpose() * _model
    Eigen::Matrix4f rot4(Eigen::Matrix4f::Identity());
    rot4.block(0, 0, 3, 3) = rotation;
    _model = orient * rot4 * orient.transpose() * _model;
}

void SurfaceMesh::homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const Utils::Frame3f &ref_frame) {
    Eigen::Matrix4f orient(Eigen::Matrix4f::Identity());
    orient.block(0, 0, 3, 3) = ref_frame.getWorldRotation();
    _model = Utils::translate<float>(_model, -ref_frame.origin());
    // model = rot * rotation * rot.transpose() * _model
    _model = orient * trans * orient.transpose() * _model;
}

} // namespace Geometry
} // namespace Vernon
