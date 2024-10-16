#include "polygon_mesh.h"
#include "geometry/algorithm/marching_cubes.h"
#include "logger/logger.h"
#include "macro.h"
#include "mesh_loader.h"
// #include "render/mesh_render_pass.h"
#include "scene/assets.h"
#include "utils/kdtree.h"

#include <fstream>

namespace Vernon {
namespace Geometry {
PolygonMesh::PolygonMesh() : Primitive(), _transparency(0.0) { primitive_type = POLYGON_MESH; }

PolygonMesh::PolygonMesh(const std::string &objFilePath) : Primitive(), _transparency(0.0) {
    primitive_type = POLYGON_MESH;
    ObjLoader obj_loader(objFilePath);
    obj_loader >> *this;
}

PolygonMesh::PolygonMesh(const PolygonMesh &pm) { *this = pm; }

PolygonMesh &PolygonMesh::operator=(const PolygonMesh &pm) {
    deepCopyWithMesh(pm);
    material_group = pm.material_group;
    uv_map = pm.uv_map;
    if (pm.uv_mapping)
        uv_mapping.reset(new PolygonMesh(*pm.uv_mapping));

    _transparency = pm._transparency;
    heat = pm.heat;
    return *this;
}

PolygonMesh::PolygonMesh(PolygonMesh &&pm) { *this = pm; }

PolygonMesh &PolygonMesh::operator=(PolygonMesh &&pm) {
    for (auto &v : pm.vertex_map) {
        vertex_map[v.first] = v.second;
    }
    pm.vertex_map.clear();
    for (auto &f : pm.face_map) {
        face_map[f.first] = f.second;
    }
    pm.face_map.clear();
    for (auto &half_edge : pm.half_edge_map) {
        half_edge_map[half_edge.first] = half_edge.second;
    }
    pm.half_edge_map.clear();
    for (auto &uni_edge : pm.undirected_edge_map) {
        undirected_edge_map[uni_edge.first] = uni_edge.second;
    }
    pm.undirected_edge_map.clear();
    material_group = std::move(pm.material_group);
    uv_map = pm.uv_map;
    if (pm.uv_mapping) {
        uv_mapping = std::move(pm.uv_mapping);
        pm.uv_mapping.reset();
    }

    boundries = std::move(pm.boundries);
    faces_index = std::move(pm.faces_index);
    material_group = std::move(pm.material_group);
    uv_map = std::move(pm.uv_map);

    bvh = std::move(pm.bvh);

    _transparency = pm._transparency;
    max_vert_idx = pm.max_vert_idx;
    max_face_idx = pm.max_face_idx;

    // qem mesh simplification method
    error_map = std::move(pm.error_map);
    qem_edge_pairs = std::move(pm.qem_edge_pairs);
    // sort by quadric error
    quadric_error = std::move(pm.quadric_error);
    // heat method for geodisc distance
    heat = std::move(pm.heat);
    return *this;
}

Eigen::Vector3f ComputeNormal(Eigen::Vector3f &p, const std::vector<HalfEdgeEdge *> &edge_set) {
    Eigen::Vector3f normal(0.0, 0.0, 0.0);
    int n = edge_set.size();
    if (n < 2)
        return normal;
    for (int i = n - 1; i >= 0; --i) {
        if (edge_set.at(i)->face != NULL) {
            Eigen::Vector3f direction0 = edge_set.at(i)->vertex->position - p;
            Eigen::Vector3f direction1 = edge_set.at(i)->prev->prev->vertex->position - p;
            Eigen::Vector3f face_norm = direction0.cross(direction1);
            normal += face_norm;
            edge_set.at(i)->face->normal = face_norm.normalized();
        }
    }
    normal /= n;
    return normal.normalized();
}

std::unordered_map<int, HalfEdgeVertex *> &PolygonMesh::getVertices() { return vertex_map; }

std::unordered_map<DirectedEdge, HalfEdgeEdge *, DirectedEdge::Hash> &PolygonMesh::getHalfEdges() {
    return half_edge_map;
}

std::unordered_map<uint64_t, MeshEdge *> &PolygonMesh::getUndirectedEdges() { return undirected_edge_map; }

std::unordered_map<int, HalfEdgeFace *> &PolygonMesh::getFaces() { return face_map; }

void PolygonMesh::getVertices(std::unordered_map<int, Eigen::Vector3f> &vertices) {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        vertices[it->first] = it->second->position;
    }
}

float voronoiAreaCompute(const std::vector<HalfEdgeEdge *> &edge_set, Eigen::Vector3f &p) {
    int n = edge_set.size();
    float A_mixed = 0.0f;
    for (int i = 0; i < n; ++i) {
        Eigen::Vector3f c = edge_set.at(i)->vertex->position - p;
        Eigen::Vector3f b = edge_set.at(i)->next->vertex->position - p;
        Eigen::Vector3f a = edge_set.at(i)->next->vertex->position - edge_set.at(i)->vertex->position;
        float S = sqrtf(c.squaredNorm() * b.squaredNorm() - c.dot(b) * c.dot(b)) / 2.0;
        float cot_B = a.dot(-c) / sqrtf(a.squaredNorm() * c.squaredNorm() - a.dot(-c) * a.dot(-c));
        float cot_C = -a.dot(-b) / sqrtf(a.squaredNorm() * b.squaredNorm() - (-a).dot(-b) * (-a).dot(-b));
        if (b.dot(c) < 0) {
            A_mixed += S / 2.0;
        } else {
            if (a.dot(-c) >= 0 && (-a).dot(-b) >= 0) {
                float A = (c.squaredNorm() * cot_B + b.squaredNorm() * cot_C) / 8.0f;
                A_mixed += A;
            } else
                A_mixed += S / 4.0;
        }
    }
    return A_mixed;
}

void PolygonMesh::rayIntersection(const Geometry::Ray3f &ray, Geometry::Intersection &intersection) {
    MeshFaceIntersection mesh_inter;
    bvh.rayIntersect(ray, mesh_inter);
    mesh_inter.name = _name;
    if (intersection.type == Geometry::OBJECT_INTERSECTION) {
        static_cast<PrimitiveIntersection &>(intersection).t = mesh_inter.t;
        static_cast<PrimitiveIntersection &>(intersection).is_hit = mesh_inter.is_hit;
        static_cast<PrimitiveIntersection &>(intersection).name = mesh_inter.name;
    } else if (intersection.type == Geometry::MESHFACE_INTERSECTION) {
        // std::cout << "mesh inter name=" << mesh_inter.obj_name << std::endl;
        static_cast<MeshFaceIntersection &>(intersection) = mesh_inter;
    } else if (intersection.type == Geometry::MESHEDGE_INTERSECTION) {
        static_cast<MeshEdgeIntersection &>(intersection).is_hit = false;
        static_cast<MeshEdgeIntersection &>(intersection).t = 0;
        static_cast<MeshEdgeIntersection &>(intersection).name = mesh_inter.name;
        static_cast<MeshEdgeIntersection &>(intersection).edge_id = 0;
        if (mesh_inter.is_hit) {
            Eigen::Vector3f hit_pos = ray.position + mesh_inter.t * ray.direction;
            float min_dist = std::numeric_limits<float>::max();
            std::pair<int, int> id{-1, -1};
            int vertex_size = faces_index[mesh_inter.face_id].size();
            for (int i = 0; i < vertex_size; ++i) {
                int v1 = faces_index[mesh_inter.face_id][i];
                int v2 = faces_index[mesh_inter.face_id][(i + 1) % vertex_size];
                float dist =
                    Utils::pointDistanceToLineSegment(hit_pos, vertex_map[v1]->position, vertex_map[v2]->position);
                if (dist < min_dist) {
                    min_dist = dist;
                    id = std::pair<int, int>(v1, v2);
                }
            }
            // std::cout<<"neareast edge u="<<id.first<<",v="<<id.second<<std::endl;
            if (min_dist < 0.01f) {
                static_cast<MeshEdgeIntersection &>(intersection).is_hit = true;
                static_cast<MeshEdgeIntersection &>(intersection).t = mesh_inter.t;
                static_cast<MeshEdgeIntersection &>(intersection).name = mesh_inter.name;
                static_cast<MeshEdgeIntersection &>(intersection).edge_id = MeshEdge::getEdgeId(id.first, id.second);
            }
        }
    } else if (intersection.type == Geometry::MESHVERTEX_INTERSECTION) {
        static_cast<MeshVertexIntersection &>(intersection).is_hit = false;
        static_cast<MeshVertexIntersection &>(intersection).t = 0;
        static_cast<MeshVertexIntersection &>(intersection).name = mesh_inter.name;
        static_cast<MeshVertexIntersection &>(intersection).vertex_id = -1;
        if (mesh_inter.is_hit) {
            Eigen::Vector3f hit_pos = ray.position + mesh_inter.t * ray.direction;
            float min_dist = std::numeric_limits<float>::max();
            int id = -1;
            for (auto &v_id : faces_index[mesh_inter.face_id]) {
                float dist = (vertex_map[v_id]->position - hit_pos).norm();
                if (dist < min_dist) {
                    min_dist = dist;
                    id = v_id;
                }
            }
            // std::cout<<"neareast vertex="<<id<<std::endl;
            if (min_dist < 0.01f) {
                static_cast<MeshVertexIntersection &>(intersection).is_hit = true;
                static_cast<MeshVertexIntersection &>(intersection).t = mesh_inter.t;
                static_cast<MeshVertexIntersection &>(intersection).name = mesh_inter.name;
                static_cast<MeshVertexIntersection &>(intersection).vertex_id = id;
            }
        }
    } else {
        intersection.t = mesh_inter.t;
        intersection.is_hit = mesh_inter.is_hit;
    }
}

void PolygonMesh::regionSelection(ViewField &region, SurfaceRelation &relation,
                                  std::function<bool(SurfaceRelationType)> filter) {
    bvh.regionSelect(region, relation, filter);
    if (relation.type == OBJECT_RELATION) {
        int name_size = static_cast<SurfacePrimitiveRelation &>(relation).names.size();
        int size = static_cast<SurfacePrimitiveRelation &>(relation).relation.size() - name_size;
        for (int i = 0; i < size; ++i)
            static_cast<SurfacePrimitiveRelation &>(relation).names.emplace_back(_name);
    } else if (relation.type == MESHFACE_RELATION) {
        int name_size = static_cast<SurfacePrimitiveRelation &>(relation).names.size();
        int size = static_cast<SurfaceFaceRelation &>(relation).relation.size() - name_size;
        for (int i = 0; i < size; ++i)
            static_cast<SurfaceFaceRelation &>(relation).names.emplace_back(_name);
    } else if (relation.type == MESHEDGE_RELATION) {
        int name_size = static_cast<SurfacePrimitiveRelation &>(relation).names.size();
        int size = static_cast<SurfaceEdgeRelation &>(relation).relation.size() - name_size;
        for (int i = 0; i < size; ++i)
            static_cast<SurfaceEdgeRelation &>(relation).names.emplace_back(_name);
    } else if (relation.type == MESHVERTEX_RELATION) {
        int name_size = static_cast<SurfacePrimitiveRelation &>(relation).names.size();
        int size = static_cast<SurfaceVertexRelation &>(relation).relation.size() - name_size;
        for (int i = 0; i < size; ++i)
            static_cast<SurfaceVertexRelation &>(relation).names.emplace_back(_name);
    }
}

void PolygonMesh::saveToFile(const std::string &filename) {
    ObjLoader loader(filename);
    loader << *this;
}

void PolygonMesh::renderVertex(Scene *scene) {
    // render_pass->renderVertex(scene);
}

void PolygonMesh::renderEdge(Scene *scene) {
    // render_pass->renderEdge(scene);
}

void PolygonMesh::renderNormal(Scene *scene) {
    // render_pass->renderNormal(scene);
}

void PolygonMesh::setShadowMap(Eigen::Matrix4f &MVP, GLuint tex) {
    // render_pass->setMVP(MVP);
    // render_pass->setShadowMap(tex);
}

void PolygonMesh::setGBuffer(Render::GBuffer &buffer) {
    // render_pass->setGBuffer(buffer);
}

void PolygonMesh::enableGlobalIllumination() {
    // render_pass->setGI(true);
}
void PolygonMesh::disableGlobalIllumination() {
    // render_pass->setGI(false);
}

void PolygonMesh::render(Scene *scene) {
    // render_pass->render(scene);
}

void PolygonMesh::renderFace(Scene *scene) {
    // render_pass->renderFace(scene);
}

void PolygonMesh::renderFlattenFace(Scene *scene) {
    // render_pass->renderFlattenFace(scene);
}

void PolygonMesh::hightlightVertices(std::unordered_set<int> &v_id, const Eigen::Vector3f &color, Scene *scene) {
    // render_pass->hightlightVertices(v_id, color, scene);
}

void PolygonMesh::hightlightEdges(std::unordered_set<uint64_t> &e_id, const Eigen::Vector3f &color, Scene *scene) {
    // render_pass->hightlightEdges(e_id, color, scene);
}

void PolygonMesh::hightlightFaces(std::unordered_set<int> &f_id, const Eigen::Vector3f &color, Scene *scene) {
    // render_pass->hightlightFaces(f_id, color, scene);
}

void PolygonMesh::translateInRefFrameImpl(const Eigen::Vector3f &offset, const Utils::Frame3f &ref_frame) {
    Eigen::Vector3f world_offset = ref_frame.mapFromLocalToWorldVector(offset);
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        it->second->position += world_offset;
    }
    meshUpdate();
}

void PolygonMesh::scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const Utils::Frame3f &ref_frame) {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        Eigen::Vector3f local_pos =
            ref_frame.mapFromWorldToLocalPosition(it->second->position).cwiseProduct(scale_factor);
        it->second->position = ref_frame.mapFromLocalToWorldPosition(local_pos);
    }
    meshUpdate();
}

void PolygonMesh::rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const Utils::Frame3f &ref_frame) {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(it->second->position);
        local_pos = rotation * local_pos;
        it->second->position = ref_frame.mapFromLocalToWorldPosition(local_pos);
    }
    meshUpdate();
}

void PolygonMesh::homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const Utils::Frame3f &ref_frame) {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        Eigen::Vector3f local_pos = ref_frame.mapFromWorldToLocalPosition(it->second->position);
        Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
        tmp_pos = trans * tmp_pos;
        it->second->position = ref_frame.mapFromLocalToWorldPosition(tmp_pos.head<3>());
    }
    meshUpdate();
}

void PolygonMesh::paintColor(const Eigen::Vector3f &rgb) {
    std::shared_ptr<Render::BlinnPhongMaterial> material = std::make_shared<Render::BlinnPhongMaterial>();
    material->setDiffuseColor(rgb);
    applyMaterial(material);
}

void PolygonMesh::applyMaterial(const std::shared_ptr<Render::Material> &material) {
    for (auto it = material_group.begin(); it != material_group.end(); ++it) {
        it->second.material = material;
    }
}

void PolygonMesh::applyMaterial(const std::shared_ptr<Render::Material> &material, const std::string &mesh_group_name) {
    material_group[mesh_group_name].material = material;
}

void PolygonMesh::resetMaterial() {
    for (auto it = material_group.begin(); it != material_group.end(); ++it) {
        // it->second.material = Render::MaterialLibrary::instance().getMaterial("DefaultBlinnPhongMaterial");
        it->second.material = assets_manager.getMaterialByName("DefaultBlinnPhongMaterial");
    }
}

void PolygonMesh::renderGeodesic(Scene *scene) {}

void PolygonMesh::renderSilhouette(Scene *scene) {
    // render_pass->renderSilhouette(scene);
}

void PolygonMesh::renderShadowMap() {
    // render_pass->renderShadow();
}

void PolygonMesh::renderGBuffers() {
    // render_pass->renderGbuffer();
}

std::vector<int> PolygonMesh::getAdjacentVertexOfEdge(int u, int v) {
    std::vector<int> adjacent_vert;
    std::unordered_set<int> outer_edge;
    if (vertex_map.find(v) == vertex_map.end())
        std::cout << "not exist" << std::endl;
    std::vector<HalfEdgeEdge *> edge_set1 = getAdjacentEdge(u);
    // cout<<"exist1="<<u<<", "<<v<<endl;
    std::vector<HalfEdgeEdge *> edge_set2 = getAdjacentEdge(v);
    // cout<<"exist2="<<v<<endl;
    for (size_t i = 0; i < edge_set1.size(); ++i) {
        int vertex_id = edge_set1.at(i)->vertex->vertex_id;
        if (vertex_id != v) {
            outer_edge.insert(vertex_id);
            adjacent_vert.emplace_back(vertex_id);
        }
    }
    for (size_t i = 0; i < edge_set2.size(); ++i) {
        int vertex_id = edge_set2.at(i)->vertex->vertex_id;
        if (outer_edge.find(vertex_id) == outer_edge.end() && vertex_id != u) {
            outer_edge.insert(vertex_id);
            adjacent_vert.emplace_back(vertex_id);
        }
    }
    return adjacent_vert;
}

void PolygonMesh::buildHierachyBoundBox() {
    float min_x = std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float min_z = std::numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        Eigen::Vector3f &tmp_vertex = it->second->position;
        min_x = tmp_vertex.x() < min_x ? tmp_vertex.x() : min_x;
        min_y = tmp_vertex.y() < min_y ? tmp_vertex.y() : min_y;
        min_z = tmp_vertex.z() < min_z ? tmp_vertex.z() : min_z;

        max_x = tmp_vertex.x() > max_x ? tmp_vertex.x() : max_x;
        max_y = tmp_vertex.y() > max_y ? tmp_vertex.y() : max_y;
        max_z = tmp_vertex.z() > max_z ? tmp_vertex.z() : max_z;
    }
    aabb.buildBox(Eigen::Vector3f(min_x, min_y, min_z), Eigen::Vector3f(max_x, max_y, max_z));
    auto begin = std::chrono::steady_clock::now();
    auto begin_ms = std::chrono::duration_cast<std::chrono::milliseconds>(begin.time_since_epoch());

    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int face_id = it->first;
        min_x = std::numeric_limits<float>::max();
        min_y = std::numeric_limits<float>::max();
        min_z = std::numeric_limits<float>::max();
        max_x = -min_x;
        max_y = -min_y;
        max_z = -min_z;
        for (auto &v_id : faces_index[face_id]) {
            Eigen::Vector3f &vertex_position = vertex_map[v_id]->position;
            min_x = vertex_position.x() < min_x ? vertex_position.x() : min_x;
            min_y = vertex_position.y() < min_y ? vertex_position.y() : min_y;
            min_z = vertex_position.z() < min_z ? vertex_position.z() : min_z;

            max_x = vertex_position.x() > max_x ? vertex_position.x() : max_x;
            max_y = vertex_position.y() > max_y ? vertex_position.y() : max_y;
            max_z = vertex_position.z() > max_z ? vertex_position.z() : max_z;
        }
        it->second->axisAlignBoundBox().buildBox(Eigen::Vector3f(min_x, min_y, min_z),
                                                 Eigen::Vector3f(max_x, max_y, max_z));
    }
    bvh.clear();
    bvh.buildBVHTree(
        face_map.begin(), face_map.end(),
        [](auto it) {
            Utils::BVHPrimitive prim;
            HalfEdgeFace *face = it->second;
            prim.aabb = &face->axisAlignBoundBox();
            prim.centroid = &face->centroid();
            prim.ray_intersection = [face](const Geometry::Ray3f &ray, Geometry::Intersection &intersection) {
                face->rayIntersection(ray, intersection);
            };
            prim.region_selection = [face](Geometry::ViewField &region, Geometry::SurfaceRelation &relation,
                                           std::function<bool(Geometry::SurfaceRelationType)> filter) {
                face->regionSelection(region, relation, filter);
            };
            return prim;
        },
        Utils::BVHTree::HLBVH);

    auto end = std::chrono::steady_clock::now();
    auto end_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end.time_since_epoch());
    VLogging.getLogger("Mesh").VDebug("mesh bvh build cost={}", end_ms.count() - begin_ms.count());
    // bvh.printTree();
}

void generateGrid(size_t x, size_t y, size_t z, float grid_len, Grid &grids) {
    grids.v[0] = Eigen::Vector3f(x * grid_len - 2.0f, y * grid_len - 2.0f, z * grid_len - 2.0f);
    grids.v[1] = Eigen::Vector3f(grids.v[0](0) + grid_len, grids.v[0](1), grids.v[0](2));
    grids.v[2] = Eigen::Vector3f(grids.v[1](0), grids.v[1](1), grids.v[1](2) + grid_len);
    grids.v[3] = Eigen::Vector3f(grids.v[0](0), grids.v[0](1), grids.v[0](2) + grid_len);

    grids.v[4] = Eigen::Vector3f(grids.v[0](0), grids.v[0](1) + grid_len, grids.v[0](2));
    grids.v[5] = Eigen::Vector3f(grids.v[4](0) + grid_len, grids.v[4](1), grids.v[4](2));
    grids.v[6] = Eigen::Vector3f(grids.v[5](0), grids.v[5](1), grids.v[5](2) + grid_len);
    grids.v[7] = Eigen::Vector3f(grids.v[4](0), grids.v[4](1), grids.v[4](2) + grid_len);
}

void generateGrids(BoundBox3f &bb, ImplicitSurface *surface, float grid_len, std::vector<Grid> &grids) {
    Eigen::Vector3f min_vert = bb.minVertex();
    Eigen::Vector3f max_vert = bb.maxVertex();
    float truncation = 0.16;
    std::unordered_set<Eigen::Vector3i, Vector3iHash> grid_set;
    for (float i = min_vert.x(); i <= max_vert.x(); i += grid_len) {
        for (float j = min_vert.y(); j <= max_vert.y(); j += grid_len) {
            for (float k = min_vert.z(); k <= max_vert.z(); k += grid_len) {
                size_t x_index = (size_t)((i + 2.0f) / grid_len);
                size_t y_index = (size_t)((j + 2.0f) / grid_len);
                size_t z_index = (size_t)((k + 2.0f) / grid_len);
                Eigen::Vector3i index(x_index, y_index, z_index);
                if (grid_set.find(index) == grid_set.end()) {
                    Grid grid;
                    float min_sdf = std::numeric_limits<float>::max();
                    float max_sdf = std::numeric_limits<float>::min();
                    bool same_sign = true;
                    bool start_sign = true;
                    bool valid = true;
                    generateGrid(x_index, y_index, z_index, grid_len, grid);
                    for (int c = 0; c < 8; ++c) {
                        float sdf = surface->compute(grid.v[c]);
                        if (isnan(sdf)) {
                            valid = false;
                            break;
                        }
                        if (c == 0 && sdf < 0)
                            start_sign = false;
                        if (c > 0 && ((sdf > 0) != start_sign))
                            same_sign = false;
                        if (min_sdf > fabs(sdf))
                            min_sdf = fabs(sdf);
                        if (max_sdf < fabs(sdf))
                            max_sdf = fabs(sdf);
                    }

                    if (valid && (min_sdf < truncation || !same_sign)) {
                        grids.emplace_back(grid);
                    }
                }
            }
        }
    }
}

void DownSample(std::vector<Eigen::Vector3f> &points, std::vector<Eigen::Vector3f> &normals, float grid_len) {
    std::unordered_map<Eigen::Vector3i, std::pair<int, int>, Vector3iHash> grid_set;
    std::vector<Eigen::Vector3f> old_points = points;
    std::vector<Eigen::Vector3f> old_normals = normals;
    int new_size = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        size_t x_index = (size_t)((points[i](0) + 2.0f) / grid_len);
        size_t y_index = (size_t)((points[i](1) + 2.0f) / grid_len);
        size_t z_index = (size_t)((points[i](2) + 2.0f) / grid_len);
        Eigen::Vector3i index(x_index, y_index, z_index);
        if (grid_set.find(index) == grid_set.end()) {
            Grid grid;
            generateGrid(x_index, y_index, z_index, grid_len, grid);
            grid_set[index] = std::pair<int, int>(i, 1);
            ++new_size;
        } else {
            old_points[grid_set[index].first] += old_points[i];
            old_normals[grid_set[index].first] += old_normals[i];
            ++grid_set[index].second;
        }
    }
    points.resize(new_size);
    normals.resize(new_size);
    int k = 0;
    for (auto it = grid_set.begin(); it != grid_set.end(); ++it) {
        int i = it->second.first;
        int n = it->second.second;
        points[k] = old_points[i] / n;
        normals[k] = old_normals[i] / n;
        ++k;
    }
}

size_t getNearestNodeID(Eigen::Vector3f &v, std::vector<Eigen::Vector3f> &points,
                        std::vector<Eigen::Vector3f> &normals) {
    float minDist = std::numeric_limits<float>::max();
    size_t index = 0;
    for (size_t i = 0; i < normals.size(); ++i) {
        float dist = (v - points[i]).lpNorm<1>();
        if (dist < minDist) {
            minDist = dist;
            index = i;
        }
    }
    return index;
    // return (v - points[index]).dot(normals[index]);
}

void PolygonMesh::reconstructMesh(const std::string &pointsCloudFilePath) {
    std::ifstream file(pointsCloudFilePath);
    if (!file.is_open()) {
        std::cerr << "object file " << pointsCloudFilePath << " open failed" << std::endl;
        return;
    }
    std::string line;
    std::vector<Eigen::Vector3f> points;
    while (getline(file, line)) {
        std::string value;
        std::stringstream ss(line);
        if (ss >> value) {
            if (value == "v") {
                Eigen::Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                points.emplace_back(point);
            }
        }
    }
    file.close();
    Utils::KdTree kd_tree(points);
    BoundBox3f bb(points.begin(), points.end());
    Graph g;
    float eps = 0.05f;
    int Nbhd = 10;
    float radius = 0.5f;
    int idx = 0;
    float max_z = std::numeric_limits<float>::min();
    size_t n = points.size();
    // int mode = Biharmonic;
    int mode = Triharmonic;
    std::vector<Eigen::Vector3f> normals(n, Eigen::Vector3f::Zero());
    std::vector<Eigen::Vector3f> centers(n, Eigen::Vector3f::Zero());
    std::vector<std::vector<int> *> vertex_index(n);
    for (size_t k = 0; k < n; ++k) {
        if (points[k](2) > max_z) {
            max_z = points[k](2);
            idx = k;
        }
        std::vector<int> *vertex_set = kd_tree.kNN(radius, Nbhd, points[k]);
        // vector<int> *vertex_set = kd_tree.verify(radius, Nbhd, points,
        // points[k]);
        vertex_index[k] = vertex_set;
        Eigen::Vector3f center(Eigen::Vector3f::Zero());
        for (size_t i = 0; i < vertex_set->size(); ++i) {
            int id = vertex_set->at(i);
            center += points[id];
        }
        center /= vertex_set->size();
        centers[k] = center;
        Eigen::Matrix3f cv(Eigen::Matrix3f::Zero());
        for (size_t i = 0; i < vertex_set->size(); ++i) {
            int id = vertex_set->at(i);
            Eigen::Vector3f tmp = points[id] - center;
            cv += tmp * tmp.transpose();
        }
        Eigen::JacobiSVD<Eigen::MatrixXf> svd(cv, Eigen::ComputeThinU | Eigen::ComputeThinV);
        auto U = svd.matrixU();
        auto singular_values = svd.singularValues();

        Eigen::Vector3f normal = U.block<3, 1>(0, 2);
        // std::cout<<U<<std::endl;
        normal.normalize();
        normals[k] = normal;
        // delete vertex_set;
    }
    std::cout << "EMST begin: " << n << std::endl;
    g.EMST(points);
    std::cout << "Generate dense graph: " << g.adjacent_table.size() << std::endl;
    for (int i = 0; i < n; ++i) {
        for (auto it = g.adjacent_table[i].begin(); it != g.adjacent_table[i].end(); ++it) {
            float cost = 1.0f - abs(normals[it->first].dot(normals[i]));
            g.updateCost(it->first, i, cost);
        }
    }
    for (size_t k = 0; k < n; ++k) {
        std::vector<int> *vertex_set = vertex_index[k];
        for (size_t i = 0; i < vertex_set->size(); ++i) {
            int id = vertex_set->at(i);
            if (id != k) {
                float cost = 1.0f - abs(normals[k].dot(normals[id]));
                EdgeNode e0(k, id, cost);
                EdgeNode e1(id, k, cost);
                g.addEdge(e0);
                g.addEdge(e1);
            }
        }
        delete vertex_set;
    }
    std::cout << "MST begin" << std::endl;
    std::unique_ptr<Graph> MSTGraph = g.MST(idx);

    if (normals[idx](2) < 0.0f) {
        normals[idx] = -normals[idx];
    }
    std::vector<bool> visited(n, false);
    MSTGraph->depthFirstTraverse(idx, normals, visited);
    float grid_len = 0.075;
    // DownSample(points, normals, grid_len);
    SDFSurface *surface = new SDFSurface(points, normals);

    std::vector<Grid> grids;
    generateGrids(bb, surface, grid_len, grids);
    for (size_t j = 0; j < grids.size(); ++j)
        generateImplicitSurface(surface, 0.0f, grids[j]);
    // ComputeVertexNormal();
    meshFinalized();
    //    for(int i = 0; i<points.size();++i){
    //        addVertex(i, points[i]);
    //        vertex_map[i]->normal = normals[i];
    //    }
    // RBF
    //    n = points.size();
    //    vector<float> fi;
    //    for(size_t i = 0; i < n; ++i){
    //        Vector3f pos_node = points[i] + eps * normals[i];
    //        //float sdf = getNearestNodeSdf(pos_node, points, normals);
    //        if(getNearestNodeID(pos_node, points, normals) == i){
    //            points.emplace_back(pos_node);
    //            fi.emplace_back(eps);
    //        }
    //    }
    //    for(size_t i = 0; i < n; ++i){
    //        Vector3f neg_node = points[i] - eps * normals[i];
    //        //float sdf = getNearestNodeSdf(neg_node, points, normals);
    //        if(getNearestNodeID(neg_node, points, normals) == i){
    //            points.emplace_back(neg_node);
    //            fi.emplace_back(-eps);
    //        }
    //    }
    //    size_t N = points.size();
    //    VectorXf d(N + 4);
    //    for(size_t i = 0;  i < N + 4; ++i){
    //        if(i < n || i >= N)
    //            d(i) = 0;
    //        else{
    //            int index = i - n;
    //            d(i) = fi[index];
    //        }
    //    }

    //    double stiffness = 0.0;
    //    double denoise = 8.0 * N * PI * stiffness;
    //    MatrixXf B(N + 4, N + 4);
    //    for(size_t i = 0; i < N + 4; ++i){
    //        for(size_t j = i; j < N + 4; ++j){
    //            if(i < N && j < N){
    //                float r = (points[i] - points[j]).lpNorm<1>();
    //                //cout<<r<<endl;
    //                B(i,j) = RBFfunction(mode, r);
    //                if(i == j)
    //                    B(i,j) -= denoise;
    //            }else if(i < N && j >= N){
    //                if(j == N)
    //                    B(i, j) = 1;
    //                else
    //                    B(i, j) = points[i](j - N - 1);
    //            }else
    //                B(i, j) = 0;
    //            if(i != j)
    //                B(j, i) = B(i, j);
    //        }
    //    }
    //    VectorXf lambda_c = B.fullPivHouseholderQr().solve(d);
    //    RBFSurface *surface = new RBFSurface(mode, lambda_c, points, normals);
    //    cout<<"mc start"<<endl;
    //    vector<Grid> grids;
    //    generateGrids(bb, surface, grid_len, grids);
    //    for(size_t j = 0; j < grids.size(); ++j)
    //        generateImplicitSurface(surface, 0.0f, grids[j]);
    //    ComputeVertexNormal();
    // VectorXf lambda_c = B.bdcSvd(Eigen::ComputeThinU |
    // Eigen::ComputeThinV).solve(d);
    //    for(size_t i = 0; i <  n; ++i){
    //        size_t x_index = (size_t)((points[i](0) + 2.0f)/0.1f);
    //        size_t y_index = (size_t)((points[i](1) + 2.0f)/0.1f);
    //        size_t z_index = (size_t)((points[i](2) + 2.0f)/0.1f);
    //        vector<Grid> grids;
    //        generateGrids(x_index, y_index, z_index, grids);
    //        for(size_t j = 0; j < grids.size(); ++j)
    //            generateImplicitSurface(surface, 0.0f, grids[j]);
    //        ComputeVertexNormal();
    //    }
}

void PolygonMesh::generateImplicitSurface(const BoundBox3f &region, int level,
                                          std::unique_ptr<ImplicitSurface> &surface) {
    std::unique_ptr<MarchingCubes> mc = std::make_unique<MarchingCubes>(region, level);
    std::vector<Utils::OctreeNode *> nodeList = mc->octree->getLeefNode();
    int vertex_idx = 0;
    int face_idx = 0;
    std::map<Eigen::Vector3f, int, Vector3fCmp> v_map;

    for (size_t i = 0; i < nodeList.size(); ++i) {
        Utils::OctreeNode *node = nodeList.at(i);
        int cubeindex = 0;
        std::vector<Eigen::Vector3f> v(8, Eigen::Vector3f::Zero());
        v[0] = Eigen::Vector3f(node->x_range.first, node->y_range.first, node->z_range.first);
        v[1] = Eigen::Vector3f(node->x_range.second, node->y_range.first, node->z_range.first);
        v[2] = Eigen::Vector3f(node->x_range.second, node->y_range.first, node->z_range.second);
        v[3] = Eigen::Vector3f(node->x_range.first, node->y_range.first, node->z_range.second);
        v[4] = Eigen::Vector3f(node->x_range.first, node->y_range.second, node->z_range.first);
        v[5] = Eigen::Vector3f(node->x_range.second, node->y_range.second, node->z_range.first);
        v[6] = Eigen::Vector3f(node->x_range.second, node->y_range.second, node->z_range.second);
        v[7] = Eigen::Vector3f(node->x_range.first, node->y_range.second, node->z_range.second);
        if (surface->compute(v[0]) < 0)
            cubeindex |= 1;
        if (surface->compute(v[1]) < 0)
            cubeindex |= 2;
        if (surface->compute(v[2]) < 0)
            cubeindex |= 4;
        if (surface->compute(v[3]) < 0)
            cubeindex |= 8;
        if (surface->compute(v[4]) < 0)
            cubeindex |= 16;
        if (surface->compute(v[5]) < 0)
            cubeindex |= 32;
        if (surface->compute(v[6]) < 0)
            cubeindex |= 64;
        if (surface->compute(v[7]) < 0)
            cubeindex |= 128;
        /* Cube is entirely in/out of the surface */
        if (mc->edgeTable[cubeindex] == 0)
            continue;

        /* Find the vertices where the surface intersects the cube */
        std::vector<Eigen::Vector3f> vertlist(12, Eigen::Vector3f::Zero());
        if (mc->edgeTable[cubeindex] & 1)
            vertlist[0] =
                v[0] - surface->compute(v[0]) * (v[1] - v[0]) / (surface->compute(v[1]) - surface->compute(v[0]));
        if (mc->edgeTable[cubeindex] & 2)
            vertlist[1] =
                v[1] - surface->compute(v[1]) * (v[2] - v[1]) / (surface->compute(v[2]) - surface->compute(v[1]));
        if (mc->edgeTable[cubeindex] & 4)
            vertlist[2] =
                v[2] - surface->compute(v[2]) * (v[3] - v[2]) / (surface->compute(v[3]) - surface->compute(v[2]));
        if (mc->edgeTable[cubeindex] & 8)
            vertlist[3] =
                v[3] - surface->compute(v[3]) * (v[0] - v[3]) / (surface->compute(v[0]) - surface->compute(v[3]));
        if (mc->edgeTable[cubeindex] & 16)
            vertlist[4] =
                v[4] - surface->compute(v[4]) * (v[5] - v[4]) / (surface->compute(v[5]) - surface->compute(v[4]));
        if (mc->edgeTable[cubeindex] & 32)
            vertlist[5] =
                v[5] - surface->compute(v[5]) * (v[6] - v[5]) / (surface->compute(v[6]) - surface->compute(v[5]));
        if (mc->edgeTable[cubeindex] & 64)
            vertlist[6] =
                v[6] - surface->compute(v[6]) * (v[7] - v[6]) / (surface->compute(v[7]) - surface->compute(v[6]));
        if (mc->edgeTable[cubeindex] & 128)
            vertlist[7] =
                v[7] - surface->compute(v[7]) * (v[4] - v[7]) / (surface->compute(v[4]) - surface->compute(v[7]));
        if (mc->edgeTable[cubeindex] & 256)
            vertlist[8] =
                v[0] - surface->compute(v[0]) * (v[4] - v[0]) / (surface->compute(v[4]) - surface->compute(v[0]));
        if (mc->edgeTable[cubeindex] & 512)
            vertlist[9] =
                v[1] - surface->compute(v[1]) * (v[5] - v[1]) / (surface->compute(v[5]) - surface->compute(v[1]));
        if (mc->edgeTable[cubeindex] & 1024)
            vertlist[10] =
                v[2] - surface->compute(v[2]) * (v[6] - v[2]) / (surface->compute(v[6]) - surface->compute(v[2]));
        if (mc->edgeTable[cubeindex] & 2048)
            vertlist[11] =
                v[3] - surface->compute(v[3]) * (v[7] - v[3]) / (surface->compute(v[7]) - surface->compute(v[3]));

        /* Create the triangle */
        for (int j = 0; mc->triTable[cubeindex][j] != -1; j += 3) {
            std::vector<int> vert_idx(3, 0);
            Eigen::Vector3f p1 = vertlist[mc->triTable[cubeindex][j]];
            Eigen::Vector3f p2 = vertlist[mc->triTable[cubeindex][j + 1]];
            Eigen::Vector3f p3 = vertlist[mc->triTable[cubeindex][j + 2]];
            auto it1 = v_map.find(p1);
            if (it1 != v_map.end()) {
                vert_idx[0] = it1->second;
            } else {
                vert_idx[0] = vertex_idx++;
                v_map.insert({p1, vert_idx[0]});
                addVertex(vert_idx[0], p1);
            }
            auto it2 = v_map.find(p2);
            if (it2 != v_map.end()) {
                vert_idx[1] = it2->second;
            } else {
                vert_idx[1] = vertex_idx++;
                v_map.insert({p2, vert_idx[1]});
                addVertex(vert_idx[1], p2);
            }
            auto it3 = v_map.find(p3);
            if (it3 != v_map.end()) {
                vert_idx[2] = it3->second;
            } else {
                vert_idx[2] = vertex_idx++;
                v_map.insert({p3, vert_idx[2]});
                addVertex(vert_idx[2], p3);
            }
            std::unordered_set<int> vert_set;
            vert_set.insert(vert_idx[0]);
            vert_set.insert(vert_idx[1]);
            vert_set.insert(vert_idx[2]);
            if (vert_set.size() == 3)
                addFace(face_idx++, vert_idx);
        }
    }
    max_vert_idx = vertex_idx;
    // ComputeVertexNormal();
    meshFinalized();
}

void PolygonMesh::generateImplicitSurface(ImplicitSurface *surface, float iso, Grid &grid) {
    MarchingCubes *mc = new MarchingCubes();
    int cubeindex = 0;
    std::vector<Eigen::Vector3f> v(8, Eigen::Vector3f::Zero());
    for (int i = 0; i < 8; ++i) {
        v[i] = grid.v[i];
    }
    if (surface->compute(v[0]) < iso)
        cubeindex |= 1;
    if (surface->compute(v[1]) < iso)
        cubeindex |= 2;
    if (surface->compute(v[2]) < iso)
        cubeindex |= 4;
    if (surface->compute(v[3]) < iso)
        cubeindex |= 8;
    if (surface->compute(v[4]) < iso)
        cubeindex |= 16;
    if (surface->compute(v[5]) < iso)
        cubeindex |= 32;
    if (surface->compute(v[6]) < iso)
        cubeindex |= 64;
    if (surface->compute(v[7]) < iso)
        cubeindex |= 128;
    /* Cube is entirely in/out of the surface */
    if (mc->edgeTable[cubeindex] == 0)
        return;

    /* Find the vertices where the surface intersects the cube */
    std::vector<Eigen::Vector3f> vertlist(12, Eigen::Vector3f::Zero());
    if (mc->edgeTable[cubeindex] & 1)
        vertlist[0] =
            v[0] + (iso - surface->compute(v[0])) * (v[1] - v[0]) / (surface->compute(v[1]) - surface->compute(v[0]));
    if (mc->edgeTable[cubeindex] & 2)
        vertlist[1] =
            v[1] + (iso - surface->compute(v[1])) * (v[2] - v[1]) / (surface->compute(v[2]) - surface->compute(v[1]));
    if (mc->edgeTable[cubeindex] & 4)
        vertlist[2] =
            v[2] + (iso - surface->compute(v[2])) * (v[3] - v[2]) / (surface->compute(v[3]) - surface->compute(v[2]));
    if (mc->edgeTable[cubeindex] & 8)
        vertlist[3] =
            v[3] + (iso - surface->compute(v[3])) * (v[0] - v[3]) / (surface->compute(v[0]) - surface->compute(v[3]));
    if (mc->edgeTable[cubeindex] & 16)
        vertlist[4] =
            v[4] + (iso - surface->compute(v[4])) * (v[5] - v[4]) / (surface->compute(v[5]) - surface->compute(v[4]));
    if (mc->edgeTable[cubeindex] & 32)
        vertlist[5] =
            v[5] + (iso - surface->compute(v[5])) * (v[6] - v[5]) / (surface->compute(v[6]) - surface->compute(v[5]));
    if (mc->edgeTable[cubeindex] & 64)
        vertlist[6] =
            v[6] + (iso - surface->compute(v[6])) * (v[7] - v[6]) / (surface->compute(v[7]) - surface->compute(v[6]));
    if (mc->edgeTable[cubeindex] & 128)
        vertlist[7] =
            v[7] + (iso - surface->compute(v[7])) * (v[4] - v[7]) / (surface->compute(v[4]) - surface->compute(v[7]));
    if (mc->edgeTable[cubeindex] & 256)
        vertlist[8] =
            v[0] + (iso - surface->compute(v[0])) * (v[4] - v[0]) / (surface->compute(v[4]) - surface->compute(v[0]));
    if (mc->edgeTable[cubeindex] & 512)
        vertlist[9] =
            v[1] + (iso - surface->compute(v[1])) * (v[5] - v[1]) / (surface->compute(v[5]) - surface->compute(v[1]));
    if (mc->edgeTable[cubeindex] & 1024)
        vertlist[10] =
            v[2] + (iso - surface->compute(v[2])) * (v[6] - v[2]) / (surface->compute(v[6]) - surface->compute(v[2]));
    if (mc->edgeTable[cubeindex] & 2048)
        vertlist[11] =
            v[3] + (iso - surface->compute(v[3])) * (v[7] - v[3]) / (surface->compute(v[7]) - surface->compute(v[3]));

    /* Create the triangle */
    for (int j = 0; mc->triTable[cubeindex][j] != -1; j += 3) {
        std::vector<int> vert_idx;
        vert_idx.emplace_back(max_vert_idx);
        vert_idx.emplace_back(max_vert_idx + 1);
        vert_idx.emplace_back(max_vert_idx + 2);
        addVertex(max_vert_idx, vertlist[mc->triTable[cubeindex][j]]);
        addVertex(max_vert_idx + 1, vertlist[mc->triTable[cubeindex][j + 1]]);
        addVertex(max_vert_idx + 2, vertlist[mc->triTable[cubeindex][j + 2]]);
        addFace(max_face_idx++, vert_idx);
        max_vert_idx += 3;
    }
    delete mc;
}

void PolygonMesh::MeanCurvature(int mode) {
    switch (mode) {
    case LaplaceBeltrami:
        LaplaceBeltramiCompute();
    case GaussBonnet:
        GaussBonnetCompute();
    default:
        std::cerr << "unknown mode" << std::endl;
        break;
    }
}

std::vector<HalfEdgeEdge *> PolygonMesh::getAdjacentEdge(int index) {
    std::vector<HalfEdgeEdge *> edge_set;
    if (vertex_map.find(index) == vertex_map.end())
        return edge_set;
    HalfEdgeVertex *vertex = vertex_map[index];
    if (!vertex) {
        std::cout << "vertex is null" << std::endl;
        return edge_set;
    }
    HalfEdgeEdge *edge = vertex->edge;
    if (!edge)
        return edge_set;
    do {
        if (!edge->pair) {
            std::cout << "no pair edge error" << std::endl;
            break;
        }
        if (!edge->pair->next) {
            std::cout << "adjacent edge error" << std::endl;
            break;
        }
        edge = edge->pair->next;
        edge_set.emplace_back(edge);
    } while (edge != vertex->edge);
    return edge_set;
}

std::vector<HalfEdgeFace *> PolygonMesh::getAdjacentFace(int index) {
    std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(index);
    int n = edge_set.size();
    std::vector<HalfEdgeFace *> face_set;
    for (int i = 0; i < n; ++i) {
        if (edge_set.at(i)->face) {
            face_set.emplace_back(edge_set.at(i)->face);
        }
    }
    return face_set;
}

void PolygonMesh::reset() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it)
        delete it->second;
    for (auto it = half_edge_map.begin(); it != half_edge_map.end(); ++it)
        delete it->second;
    for (auto it = face_map.begin(); it != face_map.end(); ++it)
        delete it->second;
    for (auto it = undirected_edge_map.begin(); it != undirected_edge_map.end(); ++it)
        delete it->second;
    vertex_map.clear();
    half_edge_map.clear();
    face_map.clear();
    undirected_edge_map.clear();
}

PolygonMesh::~PolygonMesh() {
    reset();
    VLogging.getLogger("Geometry").VDebug("PolygonMesh {} deconstruction", _name);
}

void PolygonMesh::deepCopyWithMesh(const PolygonMesh &mesh) {
    reset();
    for (auto it = mesh.vertex_map.begin(); it != mesh.vertex_map.end(); ++it) {
        addVertex(it->first, it->second->position);
    }
    for (auto it = mesh.face_map.begin(); it != mesh.face_map.end(); ++it) {
        std::vector<int> face_index;
        HalfEdgeEdge *edge = it->second->edge;
        HalfEdgeEdge *tmp = edge;
        do {
            face_index.emplace_back(tmp->vertex->vertex_id);
            tmp = tmp->next;
        } while (tmp != edge);
        addFace(it->first, face_index);
    }
    meshFinalized();
}

void PolygonMesh::CatmullClarkSubdivision() {
    std::unordered_map<int, Eigen::Vector3f> face_point;
    std::unordered_map<int, int> face_point_index;
    std::unordered_map<DirectedEdge, Eigen::Vector3f, DirectedEdge::Hash> edge_point;
    std::unordered_map<DirectedEdge, int, DirectedEdge::Hash> edge_point_index;
    std::unordered_map<int, Eigen::Vector3f> new_vertex_point;
    // cout<<"face point"<<endl;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        HalfEdgeFace *face = it->second;
        int vertex_num = 0;
        Eigen::Vector3f point(0, 0, 0);
        HalfEdgeEdge *edge = face->edge;
        HalfEdgeEdge *tmp = edge;
        do {
            point += tmp->vertex->position;
            tmp = tmp->next;
            ++vertex_num;
        } while (tmp != edge);
        point /= vertex_num;
        face_point[it->first] = point;
        face_point_index[it->first] = max_vert_idx++;
    }
    // cout<<"edge point"<<endl;
    for (auto it = half_edge_map.begin(); it != half_edge_map.end(); ++it) {
        HalfEdgeEdge *edge = it->second;
        Eigen::Vector3f point = edge->pair->vertex->position + edge->vertex->position;
        if (edge_point.find(it->first) != edge_point.end()) {
            continue;
        }
        if (edge->face == NULL || edge->pair->face == NULL) {
            // cout<<"2"<<endl;
            point /= 2.0;
        } else {
            // cout<<"3"<<endl;
            point += face_point[edge->face->face_id] + face_point[edge->pair->face->face_id];
            point /= 4.0;
        }
        edge_point[it->first] = point;
        edge_point_index[it->first] = max_vert_idx++;
        DirectedEdge reverse_edge;
        reverse_edge.u = it->first.v;
        reverse_edge.v = it->first.u;
        edge_point[reverse_edge] = point;
        edge_point_index[reverse_edge] = edge_point_index[it->first];
    }
    // cout<<"new vertex point"<<endl;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        if (it->second->isBoundary) {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(index);
            int degree = edge_set.size();
            if (degree < 2)
                new_vertex_point[index] = it->second->position;
            else {
                Eigen::Vector3f v0;
                Eigen::Vector3f v1;
                int boundry_num = 0;
                for (int i = 0; i < degree; ++i) {
                    if (edge_set.at(i)->vertex->isBoundary) {
                        if (boundry_num == 0)
                            v0 = edge_set.at(i)->vertex->position;
                        else if (boundry_num == 1) {
                            v1 = edge_set.at(i)->vertex->position;
                            break;
                        }
                        ++boundry_num;
                    }
                }
                new_vertex_point[index] = 3 * it->second->position / 4 + (v0 + v1) / 8;
            }

        } else {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(index);
            std::vector<HalfEdgeFace *> face_set = getAdjacentFace(index);
            int degree = std::min(edge_set.size(), face_set.size());
            // face_points avergae
            Eigen::Vector3f F(0, 0, 0);
            // edge_points average
            Eigen::Vector3f R(0, 0, 0);
            for (int i = 0; i < degree; ++i) {
                F += face_point[face_set.at(i)->face_id];
            }
            F /= degree;
            for (int i = 0; i < degree; ++i) {
                DirectedEdge edge_pair;
                edge_pair.u = edge_set.at(i)->vertex->vertex_id;
                edge_pair.v = edge_set.at(i)->pair->vertex->vertex_id;
                R += edge_point[edge_pair];
            }
            R /= degree;
            new_vertex_point[index] = (F + 2 * R + (degree - 3) * it->second->position) / degree;
        }
    }
    // cout<<"subdivsion start"<<endl;
    PolygonMesh subdivision_mesh;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        subdivision_mesh.addVertex(index, new_vertex_point[index]);
    }
    int face_idx = 0;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int index = it->first;
        subdivision_mesh.addVertex(face_point_index[index], face_point[index]);
        HalfEdgeEdge *edge = it->second->edge;
        HalfEdgeEdge *tmp = edge;
        // cout<<"first add"<<endl;
        do {
            DirectedEdge endpoint;
            endpoint.u = tmp->vertex->vertex_id;
            endpoint.v = tmp->pair->vertex->vertex_id;
            // std::pair<int, int> endpoint(tmp->vertex->vertex_id, tmp->pair->vertex->vertex_id);
            subdivision_mesh.addVertex(edge_point_index[endpoint], edge_point[endpoint]);
            tmp = tmp->next;
        } while (tmp != edge);
        std::vector<int> edges_vector(4, 0);
        edges_vector[0] = face_point_index[index];
        // cout<<"second add"<<endl;
        do {
            DirectedEdge endpoint;
            endpoint.u = tmp->vertex->vertex_id;
            endpoint.v = tmp->pair->vertex->vertex_id;
            // std::pair<int, int> endpoint(tmp->vertex->vertex_id, tmp->pair->vertex->vertex_id);
            edges_vector[1] = edge_point_index[endpoint];
            edges_vector[2] = tmp->vertex->vertex_id;
            tmp = tmp->next;
            endpoint.u = tmp->vertex->vertex_id;
            endpoint.v = tmp->pair->vertex->vertex_id;
            // endpoint = std::pair<int, int>(tmp->vertex->vertex_id, tmp->pair->vertex->vertex_id);
            edges_vector[3] = edge_point_index[endpoint];
            subdivision_mesh.addFace(face_idx++, edges_vector);
        } while (tmp != edge);
    }
    // cout<<"finalize"<<endl;
    subdivision_mesh.meshFinalized();
    deepCopyWithMesh(subdivision_mesh);
}

void PolygonMesh::subdivision(SubdivisionType type, int level) {
    for (int i = 0; i < level; ++i) {
        switch (type) {
        case CATNULLCLARK_SUBDIVISION:
            CatmullClarkSubdivision();
            break;
        default:
            break;
        }
    }
}

void PolygonMesh::localSubdivision(std::unordered_set<int> &face_index, std::unordered_map<int, bool> &boundry_vertex) {
    if (!face_index.size())
        return;
    std::unordered_map<DirectedEdge, Eigen::Vector3f, DirectedEdge::Hash> edge_point;
    std::unordered_map<DirectedEdge, int, DirectedEdge::Hash> edge_point_index;
    std::unordered_map<int, Eigen::Vector3f> new_vertex_point;

    std::unordered_map<DirectedEdge, HalfEdgeEdge *, DirectedEdge::Hash> local_edge_map;
    std::unordered_set<int> involved_vertex;
    for (auto it = face_index.begin(); it != face_index.end(); ++it) {
        HalfEdgeEdge *edge = face_map[*it]->edge;
        HalfEdgeEdge *tmp = edge;
        do {
            DirectedEdge edge_pair;
            edge_pair.u = tmp->vertex->vertex_id;
            edge_pair.v = tmp->pair->vertex->vertex_id;
            DirectedEdge edge_pair_reverse;
            edge_pair_reverse.u = edge_pair.v;
            edge_pair_reverse.v = edge_pair.u;
            local_edge_map[edge_pair] = half_edge_map[edge_pair];
            local_edge_map[edge_pair_reverse] = half_edge_map[edge_pair_reverse];
            involved_vertex.insert(tmp->vertex->vertex_id);
            tmp = tmp->next;
        } while (tmp != edge);
    }
    for (auto it = local_edge_map.begin(); it != local_edge_map.end(); ++it) {
        HalfEdgeEdge *edge = it->second;
        Eigen::Vector3f point = edge->pair->vertex->position + edge->vertex->position;
        if (edge_point.find(it->first) != edge_point.end()) {
            continue;
        }
        if (edge->face == NULL || edge->pair->face == NULL) {
            point /= 2.0;
        } else {
            point = 3.0 * point / 8.0;
            Eigen::Vector3f cross_point = (edge->next->vertex->position + edge->pair->next->vertex->position) / 8.0;
            point += cross_point;
        }
        edge_point[it->first] = point;
        edge_point_index[it->first] = max_vert_idx++;
        DirectedEdge edge_pair;
        edge_pair.u = it->first.v;
        edge_pair.v = it->first.u;
        edge_point[edge_pair] = point;
        edge_point_index[edge_pair] = edge_point_index[it->first];
    }
    float an = 5.0 / 8.0;
    for (auto it = involved_vertex.begin(); it != involved_vertex.end(); ++it) {
        int index = *it;
        std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(index);
        int degree = edge_set.size();
        Eigen::Vector3f F(0, 0, 0);
        for (int i = 0; i < degree; ++i) {
            F += edge_set.at(i)->vertex->position;
        }
        F /= degree;
        new_vertex_point[index] = (1.0 - an) * F + an * vertex_map[index]->position;
    }
    PolygonMesh subdivision_mesh;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        if (involved_vertex.find(index) != involved_vertex.end())
            subdivision_mesh.addVertex(index, new_vertex_point[index]);
        else
            subdivision_mesh.addVertex(index, vertex_map[index]->position);
    }
    int face_idx = 0;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int index = it->first;
        if (face_index.find(index) != face_index.end()) {
            HalfEdgeEdge *edge = it->second->edge;
            HalfEdgeEdge *tmp = edge;
            std::vector<int> original_vertex_index;
            std::vector<int> edge_vertex_index;
            do {
                DirectedEdge endpoint;
                endpoint.u = tmp->vertex->vertex_id;
                endpoint.v = tmp->pair->vertex->vertex_id;
                subdivision_mesh.addVertex(edge_point_index[endpoint], edge_point[endpoint]);
                edge_vertex_index.emplace_back(edge_point_index[endpoint]);
                original_vertex_index.emplace_back(tmp->vertex->vertex_id);
                tmp = tmp->next;
            } while (tmp != edge);
            std::vector<int> final_vert_index(3, 0);
            final_vert_index[0] = edge_vertex_index[0];
            final_vert_index[1] = original_vertex_index[0];
            final_vert_index[2] = edge_vertex_index[1];
            subdivision_mesh.addFace(face_idx++, final_vert_index);
            final_vert_index[0] = edge_vertex_index[1];
            final_vert_index[1] = original_vertex_index[1];
            final_vert_index[2] = edge_vertex_index[2];
            subdivision_mesh.addFace(face_idx++, final_vert_index);
            final_vert_index[0] = edge_vertex_index[2];
            final_vert_index[1] = original_vertex_index[2];
            final_vert_index[2] = edge_vertex_index[0];
            subdivision_mesh.addFace(face_idx++, final_vert_index);
            final_vert_index[0] = edge_vertex_index[0];
            final_vert_index[1] = edge_vertex_index[1];
            final_vert_index[2] = edge_vertex_index[2];
            subdivision_mesh.addFace(face_idx++, final_vert_index);
        } else {
            HalfEdgeEdge *edge = it->second->edge;
            HalfEdgeEdge *tmp = edge;
            std::vector<int> final_vert_index;
            do {
                final_vert_index.emplace_back(tmp->vertex->vertex_id);
                tmp = tmp->next;
            } while (tmp != edge);
            subdivision_mesh.addFace(face_idx++, final_vert_index);
        }
    }
    // cout<<"finalize"<<endl;
    subdivision_mesh.meshFinalized();
    deepCopyWithMesh(subdivision_mesh);
}

void PolygonMesh::geodesicDistanceWithHeatFlow(int vertex_id) {
    float m = 1.0f;
    float h = 0.1f;
    float t = m * h * h;
    std::vector<Eigen::Triplet<float>> A_coefficients;
    std::vector<Eigen::Triplet<float>> Lc_coefficients;

    Eigen::SparseMatrix<float> A(max_vert_idx, max_vert_idx);
    Eigen::SparseMatrix<float> Lc(max_vert_idx, max_vert_idx);
    // SparseMatrix<float> K = A - Lc;
    Eigen::VectorXf delta = Eigen::VectorXf::Zero(max_vert_idx);
    delta(vertex_id) = 1.0;
    // step I compute per vertex miu
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        HeatFlowBasedMethod hfbm;
        std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(i);
        float Ai = 0;
        // float h = 0;
        int degree = edge_set.size();
        for (int k = 0; k < degree; ++k) {
            if (edge_set.at(k)->face) {
                Eigen::Vector3f e0 = edge_set.at(k)->vertex->position - it->second->position;
                Eigen::Vector3f e1 = edge_set.at(k)->next->vertex->position - it->second->position;
                float area = e0.cross(e1).norm() / 2.0;
                Ai += area;
            }
        }
        // h /= degree;
        hfbm.time_step = m * h * h;
        Ai /= 3;
        A_coefficients.emplace_back(i, i, Ai);
        float sum = 0.0;
        for (int k = 0; k < degree; ++k) {
            float cot_alpha = 0.0;
            float cot_beta = 0.0;
            HalfEdgeEdge *neighbor = edge_set.at(k)->pair->next;
            if (edge_set.at(k)->face) {
                Eigen::Vector3f left_vec =
                    (vertex_map[i]->position - edge_set.at(k)->next->vertex->position).normalized();
                Eigen::Vector3f left_pair_vec =
                    (edge_set.at(k)->vertex->position - edge_set.at(k)->next->vertex->position).normalized();
                float cos_alpha = left_vec.dot(left_pair_vec);
                float sin_alpha = left_vec.cross(left_pair_vec).norm();
                // cout<<"cos_alpha="<<cos_alpha<<",sin_alpha="<<sin_alpha<<endl;
                cot_alpha = cos_alpha / sin_alpha;
            }
            if (edge_set.at(k)->pair->face) {
                Eigen::Vector3f right_vec = (vertex_map[i]->position - neighbor->vertex->position).normalized();
                Eigen::Vector3f right_vec_pair =
                    (edge_set.at(k)->vertex->position - neighbor->vertex->position).normalized();
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                // cout<<"cos_beta="<<cos_beta<<",sin_beta="<<sin_beta<<endl;
                cot_beta = cos_beta / sin_beta;
            }
            int j = edge_set.at(k)->vertex->vertex_id;
            float cot_val = (cot_alpha + cot_beta) / 2.0;
            if (std::isnan(cot_val)) {
                // cout<<"nan value"<<endl;
                cot_val = 0.0;
            }
            const float eps = 1e-6f;
            const float cotan_max = cos(eps) / sin(eps);
            cot_val = std::clamp(cot_val, -cotan_max, cotan_max);

            sum += cot_val;
            Lc_coefficients.emplace_back(i, j, cot_val);
        }
        Lc_coefficients.emplace_back(i, i, -sum);
        heat[i] = hfbm;
        // if(it->second->isBoundary)
        //     delta(i) = 1.0;
    }
    A.setFromTriplets(A_coefficients.begin(), A_coefficients.end());
    Lc.setFromTriplets(Lc_coefficients.begin(), Lc_coefficients.end());
    // delta = A * delta;
    // cout<<Lc<<endl;
    Eigen::SparseMatrix<float> L = A - t * Lc;
    // <<L<<endl;
    Eigen::SparseLU<Eigen::SparseMatrix<float>> LinearSolver;
    // ConjugateGradient<SparseMatrix<float>> LinearSolver;
    LinearSolver.compute(L);
    Eigen::VectorXf miu = LinearSolver.solve(delta);
    // <<"miu="<<miu<<endl;
    // step II, compute per face X and per vertex divergence of X
    std::unordered_map<int, Eigen::Vector3f> X;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int index = it->first;
        Eigen::Vector3f gradient(0.0, 0.0, 0.0);
        HalfEdgeEdge *edge = it->second->edge;
        int v0 = edge->vertex->vertex_id;
        int v1 = edge->next->vertex->vertex_id;
        int v2 = edge->pair->vertex->vertex_id;
        Eigen::Vector3f e0 = vertex_map[v2]->position - vertex_map[v1]->position;
        Eigen::Vector3f e1 = vertex_map[v0]->position - vertex_map[v2]->position;
        Eigen::Vector3f e2 = vertex_map[v1]->position - vertex_map[v0]->position;
        float Af = e2.cross(-e1).norm() / 2.0;

        gradient += miu(v0) * it->second->normal.cross(e0);
        gradient += miu(v1) * it->second->normal.cross(e1);
        gradient += miu(v2) * it->second->normal.cross(e2);
        gradient /= (2.0 * Af);
        X[index] = -gradient.normalized();
    }
    Eigen::VectorXf divergence_X = Eigen::VectorXf::Zero(max_vert_idx);
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(index);
        int size = edge_set.size();
        for (int i = 0; i < size; ++i) {
            if (edge_set.at(i)->pair->face) {
                int v0 = edge_set.at(i)->pair->vertex->vertex_id;
                int v1 = edge_set.at(i)->vertex->vertex_id;
                int v2 = edge_set.at(i)->pair->next->vertex->vertex_id;
                Eigen::Vector3f e0 = vertex_map[v2]->position - vertex_map[v1]->position;
                Eigen::Vector3f e1 = vertex_map[v2]->position - vertex_map[v0]->position;
                Eigen::Vector3f e2 = vertex_map[v1]->position - vertex_map[v0]->position;
                float cos_theta1 = e0.normalized().dot(-e2.normalized());
                float sin_theta1 = e0.normalized().cross(-e2.normalized()).norm();
                float cot_theta1 = cos_theta1 / sin_theta1;
                float cos_theta2 = e0.normalized().dot(e1.normalized());
                float sin_theta2 = e0.normalized().cross(e1.normalized()).norm();
                float cot_theta2 = cos_theta2 / sin_theta2;
                if (std::isnan(cot_theta1))
                    cot_theta1 = 0.0;
                if (std::isnan(cot_theta2))
                    cot_theta2 = 0.0;
                const float eps = 1e-6f;
                const float cotan_max = cos(eps) / sin(eps);
                // <<"e0="<<e0<<",e1="<<e1<<",e2="<<e2<<endl;
                cot_theta1 = std::clamp(cot_theta1, -cotan_max, cotan_max);
                cot_theta2 = std::clamp(cot_theta2, -cotan_max, cotan_max);
                int face_id = edge_set.at(i)->pair->face->face_id;
                // <<"X="<<X[face_id]<<endl;
                divergence_X(index) += cot_theta1 * e1.dot(X[face_id]) + cot_theta2 * e2.dot(X[face_id]);
            }
        }
        divergence_X(index) /= 2.0;
    }
    // step III, compute per vertex geodesic distance
    // ConjugateGradient<SparseMatrix<float>> LinearSolverIII;
    Eigen::SparseLU<Eigen::SparseMatrix<float>> LinearSolverIII;
    // <<"Lc="<<Lc<<endl;
    LinearSolverIII.compute(Lc);
    // <<"divergence_X="<<divergence_X<<endl;
    Eigen::VectorXf phi = LinearSolverIII.solve(divergence_X);
    float min_coff = phi.minCoeff();
    // <<"phi="<<phi<<endl;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        heat[index].distance = phi(index) - min_coff;
        heat[index].heat_miu = miu(index);
        // <<"index="<<index<<", heat="<<miu(index)<<",
        // dist="<<heat[index].distance<<endl;
    }
}

void PolygonMesh::getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices,
                                         std::unordered_map<int, bool> &boundry_vertex, int face_id,
                                         Eigen::Vector3f &center_point, float radius) {
    if (faces.find(face_id) != faces.end())
        return;
    faces.insert(face_id);
    std::unordered_map<int, bool> increment_boundry;
    HalfEdgeFace *face = face_map[face_id];
    HalfEdgeEdge *edge = face->edge;
    HalfEdgeEdge *tmp = edge;
    do {
        if (boundry_vertex.find(tmp->vertex->vertex_id) == boundry_vertex.end()) {
            increment_boundry.insert({tmp->vertex->vertex_id, false});
            boundry_vertex.insert({tmp->vertex->vertex_id, false});
        }
        vertices.insert(tmp->vertex->vertex_id);
        tmp = tmp->next;
    } while (tmp != edge);
    for (auto it = increment_boundry.begin(); it != increment_boundry.end(); ++it) {
        float dist = (vertex_map[it->first]->position - center_point).norm();
        if (dist >= radius)
            it->second = true;
    }

    for (auto it = increment_boundry.begin(); it != increment_boundry.end(); ++it) {
        if (!it->second) {
            std::vector<HalfEdgeFace *> face_set = getAdjacentFace(it->first);
            int sz = face_set.size();
            for (int i = 0; i < sz; ++i) {
                getNeighbourFaceRegion(faces, vertices, boundry_vertex, face_set.at(i)->face_id, center_point, radius);
            }
        }
    }
}

void PolygonMesh::getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices, int face_id,
                                         Eigen::Vector3f &center_point, float radius) {
    std::unordered_map<int, bool> boundry_vertex;
    getNeighbourFaceRegion(faces, vertices, boundry_vertex, face_id, center_point, radius);
}

void PolygonMesh::ComputeVertexNormal() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        Eigen::Vector3f normal = ComputeNormal(it->second->position, getAdjacentEdge(i));
        vertex_map[i]->normal = normal;
        // std::cout << "normal x="<<normal.x() <<",y="<<normal.y()<<",z="<<normal.z()<<std::endl;
    }
}

void PolygonMesh::meshFinalized() {
    ComputeVertexNormal();
    _centroid.setZero();
    // use for PolygonMesh simplify (qudric error algorithm)
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        it->second->parent = this;
        _centroid += it->second->position;
        std::vector<HalfEdgeEdge *> adj_edges = getAdjacentEdge(i);
        // cout<<"adj edge="<<adj_edges->size()<<endl;
        std::vector<HalfEdgeFace *> adj_faces = getAdjacentFace(i);
        // cout<<"adj face="<<adj_faces->size()<<endl;
        if (adj_edges.size() != adj_faces.size() || !adj_edges.size() || !adj_faces.size())
            it->second->isBoundary = true;
        else
            it->second->isBoundary = false;
        updateErrorMap(i, adj_edges);
    }
    _centroid /= vertex_map.size();
    _frame.origin() = _centroid;

    // QEM metric calculate
    qem_edge_pairs.clear();
    for (auto it = undirected_edge_map.begin(); it != undirected_edge_map.end(); ++it) {
        std::pair<int, int> uv = MeshEdge::getEdgeEndPoint(it->first);
        int u = uv.first;
        int v = uv.second;
        QEMEdgePair edge_pair;
        edge_pair.u = u;
        edge_pair.v = v;
        // EdgePair edgePair(u, v);
        updateQEMEdgePair(edge_pair);
        // edge_pair.insert(edgePair);
        std::vector<int> adjacent_vert = getAdjacentVertexOfEdge(u, v);
        quadric_error[edge_pair] = adjacent_vert;
        // quadric_error.insert({edgePair, adjacent_vert});
    }
    // render_pass.reset(new Render::MeshRenderPass(this));
    buildHierachyBoundBox();
    findBoundries();
}

void PolygonMesh::faceTriangulation(int idx) {
    std::vector<HalfEdgeVertex *> vertice = face_map[idx]->getVertices();
    int n = vertice.size();
}

void PolygonMesh::updateRenderBuffer(int update_mode) {
    // update render group
    for (auto it = material_group.begin(); it != material_group.end(); ++it) {
        if (it->second.render_group) {
            it->second.render_group->updateGroup(this, it->second, update_mode);
        }
    }
}

void PolygonMesh::meshUpdate() {
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        std::vector<int> &v_ids = faces_index[it->first];
        Eigen::Vector3f center(0, 0, 0);
        for (int i = 0; i < v_ids.size(); ++i) {
            int u = v_ids[i];
            int v = v_ids[(i + 1) % v_ids.size()];
            uint64_t e_id = MeshEdge::getEdgeId(u, v);
            undirected_edge_map[e_id]->centroid() = (vertex_map[u]->position + vertex_map[v]->position) / 2;
            center += vertex_map[u]->position;
        }
        it->second->centroid() = center / v_ids.size();
    }
    _centroid.setZero();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        _centroid += it->second->position;
        it->second->centroid() = it->second->position;
    }
    _centroid /= vertex_map.size();
    ComputeVertexNormal();
    updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
    buildHierachyBoundBox();
    if (_group) {
        // update object params and rebuild scene bvh
        _group->updatePrimitive(this);
    }
}

int PolygonMesh::allocateVertexID() {
    std::unordered_set<int> nums;
    for (auto &v : vertex_map)
        nums.insert(v.first);
    return Utils::firstMissingNonNegative(nums);
}

void PolygonMesh::addVertex(int idx, const Eigen::Vector3f &vert, const std::string &mesh_group_name) {
    if (vertex_map.find(idx) != vertex_map.end()) {
        // cout << "Vernon warning: Vertex " << idx << " has existed. Simply overwrite position" << endl;
        vertex_map[idx]->position = vert;
        return;
    }
    HalfEdgeVertex *vertex = new HalfEdgeVertex(idx, vert, this);
    vertex_map[idx] = vertex;
    if (idx > max_vert_idx - 1)
        max_vert_idx = idx + 1;
    material_group[mesh_group_name].vertex_index.insert(idx);
    // vertex_index_usage.insert(idx);
}

int PolygonMesh::addVertex(const Eigen::Vector3f &vert, const std::string &mesh_group_name) {
    int vert_idx = allocateVertexID();
    addVertex(vert_idx, vert, mesh_group_name);
    return vert_idx;
}

void PolygonMesh::addEdge(int u, int v, int face_id) {
    // already exist, then discard
    if (half_edge_map.find(DirectedEdge(u, v)) != half_edge_map.end() || u == v)
        return;
    std::vector<HalfEdgeEdge *> u_adj_edges = getAdjacentEdge(u);
    std::cout << "addEdge " << face_id << std::endl;
    if (vertex_map[v]->edge == nullptr) {
        // v is on face, u is on face or edge
        half_edge_map[DirectedEdge(u, v)] = new HalfEdgeEdge(vertex_map[v]);
        half_edge_map[DirectedEdge(v, u)] = new HalfEdgeEdge(vertex_map[u]);
        half_edge_map[DirectedEdge(u, v)]->pair = half_edge_map[DirectedEdge(v, u)];
        half_edge_map[DirectedEdge(v, u)]->pair = half_edge_map[DirectedEdge(u, v)];
        uint64_t e_id = MeshEdge::getEdgeId(u, v);
        undirected_edge_map[e_id] = new MeshEdge(half_edge_map[DirectedEdge(u, v)], half_edge_map[DirectedEdge(v, u)]);
        std::cout << "v is face" << std::endl;
        for (size_t i = 0; i < u_adj_edges.size(); ++i) {
            HalfEdgeEdge *tmp_edge = u_adj_edges.at(i);
            if (tmp_edge->face && tmp_edge->face->face_id == face_id) {
                tmp_edge->prev->next = half_edge_map[DirectedEdge(u, v)];
                half_edge_map[DirectedEdge(u, v)]->prev = tmp_edge->prev;
                tmp_edge->prev = half_edge_map[DirectedEdge(v, u)];
                half_edge_map[DirectedEdge(v, u)]->next = tmp_edge;
                half_edge_map[DirectedEdge(u, v)]->next = half_edge_map[DirectedEdge(v, u)];
                half_edge_map[DirectedEdge(v, u)]->prev = half_edge_map[DirectedEdge(u, v)];
                half_edge_map[DirectedEdge(v, u)]->face = face_map[face_id];
                half_edge_map[DirectedEdge(u, v)]->face = face_map[face_id];
                vertex_map[v]->edge = half_edge_map[DirectedEdge(v, u)];

                break;
            }
        }
    } else {
        std::cout << "u=" << u << ",v=" << v << std::endl;
        std::vector<HalfEdgeEdge *> v_adj_edges = getAdjacentEdge(v);
        std::cout << "end adj" << std::endl;
        for (size_t i = 0; i < u_adj_edges.size(); ++i) {
            HalfEdgeEdge *u_tmp_edge = u_adj_edges.at(i);
            if (!u_tmp_edge->face)
                continue;
            int f_id = u_tmp_edge->face->face_id;
            for (size_t j = 0; j < v_adj_edges.size(); ++j) {
                HalfEdgeEdge *tmp_edge = v_adj_edges.at(j);
                if (tmp_edge->face && tmp_edge->face->face_id == f_id) {
                    face_id = f_id;
                    break;
                }
            }
            if (face_id != -1)
                break;
        }
        std::cout << "v is not on face " << face_id << std::endl;
        if (face_id == -1)
            return;
        std::vector<HalfEdgeVertex *> verts = face_map[face_id]->getVertices();
        int vert_num = verts.size();
        std::vector<std::vector<int>> new_verts(2);
        int start_idx = -1;
        int end_idx = -1;
        for (int i = 0; i < vert_num; ++i) {
            std::cout << "vid=" << verts[i]->vertex_id << " ";
            if (verts[i]->vertex_id == u) {
                start_idx = i;
            } else if (verts[i]->vertex_id == v)
                end_idx = i;
        }
        std::cout << std::endl;
        int j = 0;
        for (int i = 0; i < vert_num; ++i) {
            int index = (start_idx + i) % vert_num;
            new_verts[j].emplace_back(verts[index]->vertex_id);
            if (index == end_idx) {
                ++j;
                new_verts[j].emplace_back(verts[index]->vertex_id);
            }
        }
        new_verts[j].emplace_back(u);
        for (int i = 0; i < 2; ++i) {
            std::cout << "new vert " << i << ": ";
            for (int j = 0; j < new_verts[i].size(); ++j) {
                std::cout << new_verts[i][j] << " ";
            }
            std::cout << std::endl;
        }
        deleteFace(face_id);
        std::cout << "add face0" << std::endl;
        addFace(face_id, new_verts[0]);
        std::cout << "add face1" << std::endl;
        addFace(max_face_idx, new_verts[1]);
        std::cout << "end add face" << std::endl;
    }
    std::cout << "before finalize" << std::endl;
    meshFinalized();
    std::cout << "end add edge" << std::endl;
}

int PolygonMesh::addVertexOnFace(int face_id, const Eigen::Vector3f &ref_pos) {
    Eigen::Vector3f pos = face_map[face_id]->edge->vertex->position;
    float dist = std::abs((pos - ref_pos).dot(face_map[face_id]->normal.normalized()));
    Eigen::Vector3f new_vertex_pos = ref_pos - dist * face_map[face_id]->normal.normalized();
    // int vert_id = addVertex(new_vertex_pos);
    int vert_id = addVertex(ref_pos);
    std::cout << "on face ref pos=" << ref_pos << ",proj pos=" << new_vertex_pos << std::endl;
    meshFinalized();
    return vert_id;
}

int PolygonMesh::addVertexOnEdge(uint64_t e_id, const Eigen::Vector3f &ref_pos) {
    std::pair<int, int> endpoints = MeshEdge::getEdgeEndPoint(e_id);
    int u = endpoints.first;
    int v = endpoints.second;
    Eigen::Vector3f uv_vec = vertex_map[v]->position - vertex_map[u]->position;
    Eigen::Vector3f ur_vec = ref_pos - vertex_map[u]->position;
    float proj_len = ur_vec.dot(uv_vec.normalized());
    Eigen::Vector3f new_vertex_pos = vertex_map[u]->position + proj_len * uv_vec.normalized();
    std::cout << "on edge ref pos=" << ref_pos << ",proj pos=" << new_vertex_pos << std::endl;
    int vert_id = addVertex(new_vertex_pos);
    half_edge_map[DirectedEdge(u, vert_id)] = new HalfEdgeEdge(vertex_map[vert_id]);
    half_edge_map[DirectedEdge(vert_id, u)] = new HalfEdgeEdge(vertex_map[u]);
    vertex_map[vert_id]->edge = half_edge_map[DirectedEdge(vert_id, u)];
    half_edge_map[DirectedEdge(u, vert_id)]->pair = half_edge_map[DirectedEdge(vert_id, u)];
    half_edge_map[DirectedEdge(vert_id, u)]->pair = half_edge_map[DirectedEdge(u, vert_id)];
    uint64_t u_vert_id = MeshEdge::getEdgeId(u, vert_id);
    undirected_edge_map[u_vert_id] =
        new MeshEdge(half_edge_map[DirectedEdge(u, vert_id)], half_edge_map[DirectedEdge(vert_id, u)]);
    vertex_map[u]->edge = half_edge_map[DirectedEdge(u, vert_id)];
    half_edge_map[DirectedEdge(u, v)]->prev->next = half_edge_map[DirectedEdge(u, vert_id)];
    half_edge_map[DirectedEdge(u, vert_id)]->prev = half_edge_map[DirectedEdge(u, v)]->prev;
    half_edge_map[DirectedEdge(v, u)]->next->prev = half_edge_map[DirectedEdge(vert_id, u)];
    half_edge_map[DirectedEdge(vert_id, u)]->next = half_edge_map[DirectedEdge(v, u)]->next;
    half_edge_map[DirectedEdge(u, vert_id)]->face = half_edge_map[DirectedEdge(u, v)]->face;
    half_edge_map[DirectedEdge(vert_id, u)]->face = half_edge_map[DirectedEdge(v, u)]->face;

    half_edge_map[DirectedEdge(v, vert_id)] = new HalfEdgeEdge(vertex_map[vert_id]);
    half_edge_map[DirectedEdge(vert_id, v)] = new HalfEdgeEdge(vertex_map[v]);
    half_edge_map[DirectedEdge(v, vert_id)]->pair = half_edge_map[DirectedEdge(vert_id, v)];
    half_edge_map[DirectedEdge(vert_id, v)]->pair = half_edge_map[DirectedEdge(v, vert_id)];
    uint64_t v_vert_id = MeshEdge::getEdgeId(v, vert_id);
    undirected_edge_map[v_vert_id] =
        new MeshEdge(half_edge_map[DirectedEdge(v, vert_id)], half_edge_map[DirectedEdge(vert_id, v)]);
    vertex_map[v]->edge = half_edge_map[DirectedEdge(v, vert_id)];
    half_edge_map[DirectedEdge(u, v)]->next->prev = half_edge_map[DirectedEdge(vert_id, v)];
    half_edge_map[DirectedEdge(vert_id, v)]->next = half_edge_map[DirectedEdge(u, v)]->next;
    half_edge_map[DirectedEdge(v, u)]->prev->next = half_edge_map[DirectedEdge(v, vert_id)];
    half_edge_map[DirectedEdge(v, vert_id)]->prev = half_edge_map[DirectedEdge(v, u)]->prev;

    half_edge_map[DirectedEdge(u, vert_id)]->next = half_edge_map[DirectedEdge(vert_id, v)];
    half_edge_map[DirectedEdge(vert_id, v)]->prev = half_edge_map[DirectedEdge(u, vert_id)];
    half_edge_map[DirectedEdge(v, vert_id)]->next = half_edge_map[DirectedEdge(vert_id, u)];
    half_edge_map[DirectedEdge(vert_id, u)]->prev = half_edge_map[DirectedEdge(v, vert_id)];
    half_edge_map[DirectedEdge(v, vert_id)]->face = half_edge_map[DirectedEdge(v, u)]->face;
    half_edge_map[DirectedEdge(vert_id, v)]->face = half_edge_map[DirectedEdge(u, v)]->face;
    if (half_edge_map[DirectedEdge(u, v)]->face)
        half_edge_map[DirectedEdge(u, v)]->face->edge = half_edge_map[DirectedEdge(u, vert_id)];
    if (half_edge_map[DirectedEdge(v, u)]->face)
        half_edge_map[DirectedEdge(v, u)]->face->edge = half_edge_map[DirectedEdge(v, vert_id)];

    HalfEdgeFace *face = half_edge_map[DirectedEdge(u, v)]->face;
    if (face) {
        HalfEdgeEdge *edge = face->edge;
        std::vector<int> new_vid;
        do {
            edge = edge->next;
            new_vid.emplace_back(edge->vertex->vertex_id);
        } while (edge != face->edge);
        // faces_index
        faces_index[face->face_id].clear();
        faces_index[face->face_id] = new_vid;
    }
    if (half_edge_map[DirectedEdge(v, u)]->face != face && half_edge_map[DirectedEdge(v, u)]->face) {
        face = half_edge_map[DirectedEdge(v, u)]->face;
        HalfEdgeEdge *edge = face->edge;
        std::vector<int> new_vid;
        do {
            edge = edge->next;
            new_vid.emplace_back(edge->vertex->vertex_id);
        } while (edge != face->edge);
        // faces_index
        faces_index[face->face_id].clear();
        faces_index[face->face_id] = new_vid;
    }
    delete half_edge_map[DirectedEdge(u, v)];
    delete half_edge_map[DirectedEdge(v, u)];
    half_edge_map.erase(DirectedEdge(u, v));
    half_edge_map.erase(DirectedEdge(v, u));
    delete undirected_edge_map[e_id];
    undirected_edge_map.erase(e_id);
    meshFinalized();
    return vert_id;
}

HalfEdgeEdge *getEndEdge(HalfEdgeEdge *edge) {
    HalfEdgeEdge *tmp = edge;
    HalfEdgeEdge *prev_edge = edge;
    do {
        prev_edge = tmp;
        tmp = tmp->next;
    } while (tmp != NULL && tmp != edge);
    return prev_edge;
}

#define NO_EDGE 0
#define HAVE_EDGE 1

int PolygonMesh::allocateFaceID() {
    std::unordered_set<int> nums;
    for (auto &f : face_map)
        nums.insert(f.first);
    return Utils::firstMissingNonNegative(nums);
}

int PolygonMesh::addFace(int idx, const std::vector<int> &vert_idx, const std::string &mesh_group_name) {
    if (face_map.find(idx) != face_map.end()) {
        std::cout << "face " << idx << "is existed" << std::endl;
        return -1;
    }
    if (vert_idx.size() < 3) {
        std::cout << "vertex number is less than 3" << std::endl;
        return -1;
    }
    // cout<<"face idx="<<idx<<endl;
    HalfEdgeFace *face = NULL;
    std::unordered_map<int, HalfEdgeEdge *> vert_to_neg_edge;
    std::unordered_map<int, HalfEdgeEdge *> vert_to_pos_edge;
    std::unordered_map<int, int> vert_to_trait;
    std::unordered_map<DirectedEdge, int, DirectedEdge::Hash> edge_to_trait;
    int size = vert_idx.size();
    // check whether new face has edge in prev mesh
    for (int i = 0; i < size; ++i) {
        int j = (i + 1) % size;
        int u = vert_idx[i];
        int v = vert_idx[j];
        auto edge_it = half_edge_map.find(DirectedEdge(u, v));
        if (edge_it != half_edge_map.end()) {
            if (edge_it->second->face != NULL) {
                std::cout << "edge dup, lead to unmanifold, will not add face" << std::endl;
                return -1;
            }
        }
    }
    Eigen::Vector3f face_center(0.0, 0.0, 0.0);
    for (int i = 0; i < size; ++i) {
        int j = (i + 1) % size;
        int u = vert_idx[i];
        int v = vert_idx[j];
        face_center += vertex_map[u]->position;
        auto edge_it = half_edge_map.find(DirectedEdge(u, v));
        if (edge_it != half_edge_map.end()) {
            edge_it->second->isBoundary = false;
            edge_to_trait[DirectedEdge(u, v)] = HAVE_EDGE;
        } else {
            HalfEdgeEdge *pos_edge = new HalfEdgeEdge(vertex_map[v]);
            HalfEdgeEdge *neg_edge = new HalfEdgeEdge(vertex_map[u]);
            undirected_edge_map[MeshEdge::getEdgeId(u, v)] = new MeshEdge(pos_edge, neg_edge);
            pos_edge->pair = neg_edge;
            neg_edge->pair = pos_edge;
            half_edge_map[DirectedEdge(u, v)] = pos_edge;
            half_edge_map[DirectedEdge(v, u)] = neg_edge;
            edge_to_trait[DirectedEdge(u, v)] = NO_EDGE;
        }
        if (i == 0) {
            face = new HalfEdgeFace(idx, half_edge_map[DirectedEdge(u, v)]);
            face_map[idx] = face;
        }
        half_edge_map[DirectedEdge(u, v)]->face = face;
    }
    //    for(auto it = edge_to_trait.begin(); it != edge_to_trait.end(); ++it) {
    //        cout<<"u="<<it->first.first<<",v="<<it->first.second<<", trait="<<it->second<<endl;
    //    }
    for (int i = 0; i < size; ++i) {
        int j = (i + 1) % size;
        int k = (i + 2) % size;
        int u = vert_idx[i];
        int v = vert_idx[j];
        int w = vert_idx[k];
        HalfEdgeEdge *edge_uv = half_edge_map[DirectedEdge(u, v)];
        HalfEdgeEdge *edge_vw = half_edge_map[DirectedEdge(v, w)];
        int edge_uv_trait = edge_to_trait[DirectedEdge(u, v)];
        int edge_vw_trait = edge_to_trait[DirectedEdge(v, w)];
        if (edge_uv_trait == HAVE_EDGE &&
            edge_vw_trait == HAVE_EDGE) { // edge uv and vw are all edges existed in prev mesh
            // cout<<"have edge, have edge, u="<<u<<",v="<<v<<",w="<<w<<endl;
            HalfEdgeEdge *uv_next = edge_uv->next;
            HalfEdgeEdge *vw_prev = edge_vw->prev;
            edge_uv->next = edge_vw;
            edge_vw->prev = edge_uv;
            uv_next->prev = vw_prev;
            vw_prev->next = uv_next;
            half_edge_map[DirectedEdge(v, u)]->isBoundary = false;
            half_edge_map[DirectedEdge(w, v)]->isBoundary = false;
        } else if (edge_uv_trait == HAVE_EDGE && edge_vw_trait == NO_EDGE) {
            // cout<<"have edge, no edge, u="<<u<<",v="<<v<<",w="<<w<<endl;
            HalfEdgeEdge *uv_next = edge_uv->next;
            HalfEdgeEdge *pos_edge = edge_vw;
            HalfEdgeEdge *neg_edge = edge_vw->pair;
            neg_edge->isBoundary = true;
            uv_next->prev = neg_edge;
            neg_edge->next = uv_next;
            half_edge_map[DirectedEdge(u, v)]->next = pos_edge;
            pos_edge->prev = half_edge_map[DirectedEdge(u, v)];
            half_edge_map[DirectedEdge(v, u)]->isBoundary = false;
        } else if (edge_uv_trait == NO_EDGE && edge_vw_trait == HAVE_EDGE) {
            // cout<<"no edge, have edge, u="<<u<<",v="<<v<<",w="<<w<<endl;
            HalfEdgeEdge *vw_prev = edge_vw->prev;
            HalfEdgeEdge *pos_edge = edge_uv;
            HalfEdgeEdge *neg_edge = edge_uv->pair;
            neg_edge->isBoundary = true;
            vw_prev->next = neg_edge;
            neg_edge->prev = vw_prev;
            half_edge_map[DirectedEdge(v, w)]->prev = pos_edge;
            pos_edge->next = half_edge_map[DirectedEdge(v, w)];
            half_edge_map[DirectedEdge(w, v)]->isBoundary = false;
        } else {
            // cout<<"no edge, no edge, u="<<u<<",v="<<v<<",w="<<w<<endl;
            half_edge_map[DirectedEdge(v, w)]->prev = half_edge_map[DirectedEdge(u, v)];
            half_edge_map[DirectedEdge(u, v)]->next = half_edge_map[DirectedEdge(v, w)];

            half_edge_map[DirectedEdge(v, u)]->prev = half_edge_map[DirectedEdge(w, v)];
            half_edge_map[DirectedEdge(w, v)]->next = half_edge_map[DirectedEdge(v, u)];
            half_edge_map[DirectedEdge(v, u)]->isBoundary = true;
            half_edge_map[DirectedEdge(w, v)]->isBoundary = true;
        }
        vertex_map[u]->edge = half_edge_map[DirectedEdge(u, v)];
        edge_uv->isBoundary = false;
        edge_vw->isBoundary = false;
    }
    //    for(auto it = edge_map.begin(); it != edge_map.end(); ++it) {
    //        cout<<"u="<<it->first.first<<",v="<<it->first.second<<", isboundry="<<it->second->isBoundary<<endl;
    //    }
    for (auto it = vert_idx.begin(); it != vert_idx.end(); ++it) {
        int edge_size = getAdjacentEdge(*it).size();
        int face_size = getAdjacentFace(*it).size();
        if (edge_size != face_size || !edge_size || !face_size)
            vertex_map[*it]->isBoundary = true;
        else
            vertex_map[*it]->isBoundary = false;
    }
    if (idx >= static_cast<int>(faces_index.size()))
        faces_index.resize(idx + 1);
    face->centroid() = face_center / size;
    Eigen::Vector3f e1 = vertex_map[vert_idx[1]]->position - vertex_map[vert_idx[0]]->position;
    Eigen::Vector3f e2 = vertex_map[vert_idx[2]]->position - vertex_map[vert_idx[0]]->position;
    face->normal = e1.cross(e2).normalized();
    faces_index[idx] = vert_idx;
    max_face_idx = faces_index.size();
    material_group[mesh_group_name].face_index.insert(idx);
    // face_index_usage.insert(idx);
    return 0;
}

int PolygonMesh::addFace(const std::vector<int> &vert_idx, const std::string &mesh_group_name) {
    int face_idx = allocateFaceID();
    if (!addFace(face_idx, vert_idx, mesh_group_name))
        return face_idx;
    return -1;
}

void PolygonMesh::updateErrorMap(int idx, const std::vector<HalfEdgeEdge *> &edge_set) {
    Eigen::Matrix4f Q = Eigen::Matrix4f::Zero();
    Eigen::Vector3f pos = vertex_map[idx]->position;
    int m = edge_set.size();
    for (int j = m - 1; j >= 0; --j) {
        if (edge_set.at(j)->face != NULL) {
            Eigen::Vector3f normal = edge_set.at(j)->face->normal;
            float d = -(normal.x() * pos.x() + normal.y() * pos.y() + normal.z() * pos.z());
            Eigen::Vector4f p(normal.x(), normal.y(), normal.z(), d);
            // cout << "a, b, c, d = " << normal.x() <<", "<< normal.y() << ", "
            // << normal.z() << "," << d << endl;
            Q += p * p.transpose();
        }
    }
    error_map[idx] = Q;
}

void PolygonMesh::updateQEMEdgePair(QEMEdgePair &ep) {
    Eigen::Matrix4f Q = error_map[ep.u] + error_map[ep.v];
    Eigen::Vector4f b(0.0f, 0.0f, 0.0f, 1.0f);
    Eigen::Matrix4f Q_differential = Q;
    Q_differential(3, 0) = 0.0f;
    Q_differential(3, 1) = 0.0f;
    Q_differential(3, 2) = 0.0f;
    Q_differential(3, 3) = 1.0f;
    Eigen::Vector4f v_bar = Q_differential.householderQr().solve(b);
    float error = v_bar.transpose() * Q * v_bar;
    ep.error = error;
    ep.newPos = Eigen::Vector3f(v_bar.x(), v_bar.y(), v_bar.z());
}

void PolygonMesh::updateQuadricError(int idx) {
    std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(idx);
    for (size_t i = 0; i < edge_set.size(); ++i) {
        auto it = qem_edge_pairs.find(QEMEdgePair(idx, edge_set.at(i)->vertex->vertex_id));
        std::vector<int> adjacent_vert = getAdjacentVertexOfEdge(idx, edge_set.at(i)->vertex->vertex_id);
        if (it == qem_edge_pairs.end()) {
            QEMEdgePair ep(idx, edge_set.at(i)->vertex->vertex_id);
            updateErrorMap(idx, std::move(edge_set));
            updateQEMEdgePair(ep);
            // cout<<"new ep, u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            quadric_error.insert({ep, adjacent_vert});
            qem_edge_pairs.insert(ep);
        } else {
            QEMEdgePair ep = *it;
            // cout<<"ep, u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            auto quadric_it = quadric_error.find(ep);
            updateErrorMap(idx, std::move(edge_set));
            updateQEMEdgePair(ep);
            // cout<<"after ep,
            // u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            if (quadric_it != quadric_error.end()) {
                quadric_error.erase(quadric_it);
            }
            quadric_error.insert({ep, adjacent_vert});
            qem_edge_pairs.erase(it);
            qem_edge_pairs.insert(ep);
        }
    }
}

void PolygonMesh::deleteQuadricError(int idx, const std::vector<HalfEdgeEdge *> &edge_set) {
    for (size_t i = 0; i < edge_set.size(); ++i) {
        auto it = qem_edge_pairs.find(QEMEdgePair(idx, edge_set.at(i)->vertex->vertex_id));
        QEMEdgePair ep = *it;
        quadric_error.erase(ep);
        qem_edge_pairs.erase(it);
    }
}

void PolygonMesh::edgeContraction(int u, int v, Eigen::Vector3f &newPos, std::vector<int> &adjacent_vert) {
    if (vertex_map[v]->isBoundary) {
        std::cout << "boundry" << std::endl;
        vertex_map[u]->isBoundary = true;
    }
    vertex_map[u]->position = newPos;
    HalfEdgeEdge *prev_edge = nullptr;
    HalfEdgeEdge *record_edge = nullptr;
    HalfEdgeEdge *prev_boundry = nullptr;
    HalfEdgeEdge *succ_boundry = nullptr;
    bool face2_exist = false;
    std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(v);
    std::cout << "size=" << edge_set.size() << std::endl;
    int index = 0;
    for (size_t i = 0; i < edge_set.size(); ++i) {
        if (edge_set.at(i)->vertex->vertex_id == u) {
            index = i;
            break;
        }
    }
    for (size_t i = 0; i < edge_set.size(); ++i) {
        HalfEdgeEdge *edge = edge_set.at((i + index) % edge_set.size());
        int vert_id = edge->vertex->vertex_id;
        if (edge_set.at(index % edge_set.size())->vertex->vertex_id != u) {
            std::cout << "no edge" << std::endl;
            break;
        }
        if (vert_id == u) {
            std::cout << "uv edge" << std::endl;
            half_edge_map.erase(DirectedEdge(u, v));
            half_edge_map.erase(DirectedEdge(v, u));
            if (edge->face) {
                face_map.erase(edge->face->face_id);
            }
            if (edge->pair->face) {
                face_map.erase(edge->pair->face->face_id);
            }
            if (!edge->face && edge->pair->face) {
                prev_boundry = getEndEdge(edge);
                // prev_boundry = edge->prev;
                succ_boundry = edge->next;
                // cout<<"p="<<prev_boundry<<",s="<<succ_boundry<<endl;
            } else if (edge->face && !edge->pair->face) {
                prev_boundry = getEndEdge(edge->pair);
                // prev_boundry = edge->pair->prev;
                succ_boundry = edge->pair->next;
                // cout<<"p="<<prev_boundry<<",s="<<succ_boundry<<endl;
            } else if (!edge->face && !edge->pair->face) {
                prev_boundry = getEndEdge(edge->pair);
                // prev_boundry = edge->pair->prev;
                succ_boundry = edge->next;
                if (edge_set.size() == 1) {
                    prev_boundry->next = succ_boundry;
                    record_edge = succ_boundry;
                }
            }
        } else {
            edge->pair->vertex = vertex_map[u];
            if (half_edge_map.find(DirectedEdge(u, vert_id)) != half_edge_map.end()) {
                if (half_edge_map[DirectedEdge(v, vert_id)]->next == half_edge_map[DirectedEdge(vert_id, u)]) {
                    record_edge = half_edge_map[DirectedEdge(u, vert_id)];
                    half_edge_map.erase(DirectedEdge(vert_id, u));
                    half_edge_map.erase(DirectedEdge(v, vert_id));
                    half_edge_map[DirectedEdge(vert_id, u)] = edge->pair;
                    half_edge_map[DirectedEdge(vert_id, u)]->pair = half_edge_map[DirectedEdge(u, vert_id)];
                    half_edge_map[DirectedEdge(u, vert_id)]->pair = half_edge_map[DirectedEdge(vert_id, u)];
                    prev_edge = half_edge_map[DirectedEdge(vert_id, u)];
                    vertex_map[vert_id]->edge = prev_edge;
                } else {
                    face2_exist = true;
                    HalfEdgeEdge *next_edge = half_edge_map[DirectedEdge(v, vert_id)]->next;
                    record_edge = half_edge_map[DirectedEdge(u, vert_id)];
                    half_edge_map[DirectedEdge(u, vert_id)]->next = next_edge;
                    if (prev_edge) {
                        prev_edge->next = half_edge_map[DirectedEdge(u, vert_id)];
                        if (prev_edge->face) {
                            half_edge_map[DirectedEdge(u, vert_id)]->face = prev_edge->face;
                            prev_edge->face->edge = half_edge_map[DirectedEdge(u, vert_id)];
                        } else {
                            half_edge_map[DirectedEdge(u, vert_id)]->face = nullptr;
                            half_edge_map[DirectedEdge(u, vert_id)]->isBoundary = true;
                        }
                    } else {
                        half_edge_map[DirectedEdge(u, vert_id)]->face = nullptr;
                        half_edge_map[DirectedEdge(u, vert_id)]->isBoundary = true;
                        prev_boundry->next = half_edge_map[DirectedEdge(u, vert_id)];
                    }
                    half_edge_map.erase(DirectedEdge(v, vert_id));
                    half_edge_map.erase(DirectedEdge(vert_id, v));
                    vertex_map[vert_id]->edge = half_edge_map[DirectedEdge(vert_id, u)];
                }
            } else {
                HalfEdgeEdge *next_edge = half_edge_map[DirectedEdge(v, vert_id)]->next;
                half_edge_map.erase(DirectedEdge(v, vert_id));
                half_edge_map.erase(DirectedEdge(vert_id, v));
                half_edge_map[DirectedEdge(vert_id, u)] = edge->pair;
                half_edge_map[DirectedEdge(u, vert_id)] = new HalfEdgeEdge(edge->vertex);
                record_edge = half_edge_map[DirectedEdge(u, vert_id)];
                half_edge_map[DirectedEdge(u, vert_id)]->pair = edge->pair;
                edge->pair->pair = half_edge_map[DirectedEdge(u, vert_id)];
                half_edge_map[DirectedEdge(u, vert_id)]->next = next_edge;
                if (prev_edge) {
                    prev_edge->next = half_edge_map[DirectedEdge(u, vert_id)];
                    if (prev_edge->face) {
                        half_edge_map[DirectedEdge(u, vert_id)]->face = prev_edge->face;
                        prev_edge->face->edge = prev_edge;
                    } else {
                        half_edge_map[DirectedEdge(u, vert_id)]->face = nullptr;
                        half_edge_map[DirectedEdge(u, vert_id)]->isBoundary = true;
                    }
                } else {
                    half_edge_map[DirectedEdge(u, vert_id)]->isBoundary = true;
                    half_edge_map[DirectedEdge(u, vert_id)]->face = nullptr;
                    prev_boundry->next = half_edge_map[DirectedEdge(u, vert_id)];
                }
                prev_edge = half_edge_map[DirectedEdge(vert_id, u)];
                vertex_map[vert_id]->edge = prev_edge;
            }
        }
    }
    if (prev_edge && !face2_exist) {
        prev_edge->isBoundary = true;
        prev_edge->next = succ_boundry;
    }
    vertex_map[u]->edge = record_edge;
    // cout<<"isboundry="<<vertex_map[u]->isBoundary<<endl;
    std::vector<HalfEdgeEdge *> edge_set1 = getAdjacentEdge(u);
    for (size_t i = 0; i < edge_set1.size(); ++i) {
        std::cout << "adjcent=" << edge_set1.at(i)->vertex->vertex_id << std::endl;
    }
    for (size_t i = 0; i < adjacent_vert.size(); ++i) {
        int tmp_u = adjacent_vert[i];
        std::cout << "tmp_u=" << tmp_u << std::endl;
    }
    vertex_map.erase(v);
    ComputeVertexNormal();
    for (size_t i = 0; i < adjacent_vert.size(); ++i) {
        int tmp_u = adjacent_vert[i];
        updateQuadricError(tmp_u);
    }
    updateQuadricError(u);
    deleteQuadricError(v, edge_set);
}

void PolygonMesh::deleteFace(int idx) {
    if (face_map.find(idx) == face_map.end())
        return;
    std::vector<HalfEdgeEdge *> edge_set = face_map[idx]->getEdges();
    int edge_size = edge_set.size();
    std::unordered_map<int, int> edge_traits;
    std::unordered_map<int, int> vertex_adj_edges;
    std::cout << "edge size=" << edge_size << std::endl;
    for (int i = 0; i < edge_size; ++i) {
        int u = edge_set[i]->pair->vertex->vertex_id;
        vertex_adj_edges[u] = getAdjacentEdge(u).size();
        if (edge_set[i]->pair->isBoundary) {
            edge_traits[i] = 0;
        } else {
            edge_traits[i] = 1;
        }
    }
    for (int i = 0; i < edge_size; ++i) {
        int k = (i - 1) < 0 ? (edge_size - 1) : (i - 1);
        int v = edge_set[i]->vertex->vertex_id;
        int u = edge_set[i]->pair->vertex->vertex_id;
        if (edge_traits[i] == 0) {
            std::cout << "cur is boundry" << std::endl;
            if (edge_traits[k] == 1) {
                std::cout << "prev is not boundry" << std::endl;
                half_edge_map[DirectedEdge(u, v)]->prev->next = half_edge_map[DirectedEdge(v, u)]->next;
                half_edge_map[DirectedEdge(v, u)]->next->prev = half_edge_map[DirectedEdge(u, v)]->prev;
                vertex_map[u]->edge = half_edge_map[DirectedEdge(v, u)]->next;
            } else {
                std::cout << "prev is boundry adjacent size=" << vertex_adj_edges[u] << std::endl;
                if (vertex_adj_edges[u] > 3) {
                    half_edge_map[DirectedEdge(u, v)]->prev->pair->prev->next =
                        half_edge_map[DirectedEdge(u, v)]->pair->next;
                    half_edge_map[DirectedEdge(u, v)]->pair->next->prev =
                        half_edge_map[DirectedEdge(u, v)]->prev->pair->prev;
                    vertex_map[u]->edge = half_edge_map[DirectedEdge(u, v)]->pair->next;
                } else {
                    vertex_map[u]->edge = NULL;
                }
            }
        } else {
            std::cout << "cur is not boundry" << std::endl;
            edge_set[i]->isBoundary = true;
            edge_set[i]->face = NULL;
            if (edge_traits[k] == 0) {
                std::cout << "prev is boundry" << std::endl;
                half_edge_map[DirectedEdge(u, v)]->prev = half_edge_map[DirectedEdge(u, v)]->prev->pair->prev;
                half_edge_map[DirectedEdge(u, v)]->prev->next = half_edge_map[DirectedEdge(u, v)];
                vertex_map[u]->edge = half_edge_map[DirectedEdge(u, v)];
            }
        }
        edge_set[i]->vertex->isBoundary = true;
    }
    // delete boundry edge and  vertices which no longer has connection
    std::vector<int> vid_backup;
    for (int i = 0; i < edge_size; ++i) {
        int v = edge_set[i]->vertex->vertex_id;
        int u = edge_set[i]->pair->vertex->vertex_id;
        vid_backup.emplace_back(v);
        if (edge_traits[i] == 0) {
            delete half_edge_map[DirectedEdge(u, v)];
            delete half_edge_map[DirectedEdge(v, u)];
            half_edge_map.erase(DirectedEdge(u, v));
            half_edge_map.erase(DirectedEdge(v, u));
            uint64_t e_id = MeshEdge::getEdgeId(u, v);
            delete undirected_edge_map[e_id];
            undirected_edge_map.erase(e_id);
        }
    }
    for (auto &vid : vid_backup) {
        if (vertex_map[vid]->isBoundary && vertex_map[vid]->edge == NULL) {
            delete vertex_map[vid];
            vertex_map.erase(vid);
        }
    }
    // delete vertices which no longer has connection
    delete face_map[idx];
    face_map.erase(idx);
    faces_index[idx].clear();
    for (auto it = material_group.begin(); it != material_group.end(); ++it) {
        if (it->second.face_index.find(idx) != it->second.face_index.end())
            it->second.face_index.erase(idx);
    }
    // face_index_usage.erase(idx);
    std::cout << "delete end, max face_idx=" << max_face_idx << ",delete idx=" << idx << std::endl;
}

void PolygonMesh::deleteEdge(uint64 idx) {
    std::pair<int, int> end_points = MeshEdge::getEdgeEndPoint(idx);
    int u = end_points.first;
    int v = end_points.second;
    std::vector<HalfEdgeEdge *> edge_set_u = getAdjacentEdge(u);
    std::vector<HalfEdgeEdge *> edge_set_v = getAdjacentEdge(v);
    if (edge_set_u.size() == 2 || edge_set_v.size() == 2) {
        std::cout << "edge endpoint has only 2 edjacent vertex" << std::endl;
        return;
    }
    if (!undirected_edge_map[idx]->isBoundary()) {
        HalfEdgeFace *pos_face = half_edge_map[DirectedEdge(u, v)]->face;
        vertex_map[u]->edge = half_edge_map[DirectedEdge(u, v)]->prev->pair;
        vertex_map[v]->edge = half_edge_map[DirectedEdge(v, u)]->prev->pair;
        pos_face->edge = half_edge_map[DirectedEdge(u, v)]->next;
        half_edge_map[DirectedEdge(u, v)]->prev->next = half_edge_map[DirectedEdge(v, u)]->next;
        half_edge_map[DirectedEdge(v, u)]->next->prev = half_edge_map[DirectedEdge(u, v)]->prev;
        half_edge_map[DirectedEdge(u, v)]->next->prev = half_edge_map[DirectedEdge(v, u)]->prev;
        half_edge_map[DirectedEdge(v, u)]->prev->next = half_edge_map[DirectedEdge(u, v)]->next;

        HalfEdgeFace *neg_face = half_edge_map[DirectedEdge(v, u)]->face;
        int pos_face_id = pos_face->face_id;
        int neg_face_id = neg_face->face_id;
        if (pos_face_id != neg_face_id) {
            int face_id = neg_face_id;
            delete face_map[face_id];
            face_map.erase(face_id);
            faces_index[face_id].clear();
            for (auto it = material_group.begin(); it != material_group.end(); ++it) {
                if (it->second.face_index.find(face_id) != it->second.face_index.end())
                    it->second.face_index.erase(face_id);
            }
            // face_index_usage.erase(face_id);
        }
        delete half_edge_map[DirectedEdge(u, v)];
        delete half_edge_map[DirectedEdge(v, u)];
        half_edge_map.erase(DirectedEdge(u, v));
        half_edge_map.erase(DirectedEdge(v, u));
        delete undirected_edge_map[idx];
        undirected_edge_map.erase(idx);
        HalfEdgeEdge *edge = pos_face->edge;
        std::vector<int> new_vid;
        do {
            edge = edge->next;
            edge->face = pos_face;
            new_vid.emplace_back(edge->vertex->vertex_id);
        } while (edge != pos_face->edge);
        // faces_index
        faces_index[pos_face_id].clear();
        faces_index[pos_face_id] = new_vid;
    } else {
        std::cout << "not allow to delete boundary edge" << std::endl;
    }
}

void PolygonMesh::deleteVertex(int idx) {
    HalfEdgeVertex *vert = vertex_map[idx];
    std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(idx);
    int n = edge_set.size();
    if (n == 2) {
        // delete vertex and two edge, create a new edge to connect endpoint
        int u = edge_set.at(0)->vertex->vertex_id;
        int v = edge_set.at(1)->vertex->vertex_id;
        uint64_t new_e_id = MeshEdge::getEdgeId(u, v);
        half_edge_map[DirectedEdge(u, v)] = new HalfEdgeEdge(vertex_map[v]);
        half_edge_map[DirectedEdge(v, u)] = new HalfEdgeEdge(vertex_map[u]);
        vertex_map[v]->edge = half_edge_map[DirectedEdge(v, u)];
        vertex_map[u]->edge = half_edge_map[DirectedEdge(u, v)];
        half_edge_map[DirectedEdge(u, v)]->pair = half_edge_map[DirectedEdge(v, u)];
        half_edge_map[DirectedEdge(v, u)]->pair = half_edge_map[DirectedEdge(u, v)];
        undirected_edge_map[new_e_id] =
            new MeshEdge(half_edge_map[DirectedEdge(u, v)], half_edge_map[DirectedEdge(v, u)]);
        for (int i = n - 1; i >= 0; --i) {
            HalfEdgeEdge *tmp_edge = edge_set.at(i);
            HalfEdgeEdge *tmp_edge_pair = tmp_edge->pair;
            int v_id = tmp_edge->vertex->vertex_id;
            int another_id = (v_id == u) ? v : u;
            tmp_edge->next->prev = half_edge_map[DirectedEdge(another_id, v_id)];
            half_edge_map[DirectedEdge(another_id, v_id)]->next = tmp_edge->next;
            tmp_edge_pair->prev->next = half_edge_map[DirectedEdge(v_id, another_id)];
            half_edge_map[DirectedEdge(v_id, another_id)]->prev = tmp_edge_pair->prev;
            if (tmp_edge->face)
                tmp_edge->face->edge = half_edge_map[DirectedEdge(another_id, v_id)];
            half_edge_map[DirectedEdge(another_id, v_id)]->face = tmp_edge->face;
            if (tmp_edge_pair->face)
                tmp_edge_pair->face->edge = half_edge_map[DirectedEdge(v_id, another_id)];
            half_edge_map[DirectedEdge(v_id, another_id)]->face = tmp_edge_pair->face;
            uint64_t e_id = MeshEdge::getEdgeId(idx, v_id);
            half_edge_map.erase(DirectedEdge(idx, v_id));
            half_edge_map.erase(DirectedEdge(v_id, idx));
            delete tmp_edge;
            delete tmp_edge_pair;
            delete undirected_edge_map[e_id];
            undirected_edge_map.erase(e_id);
        }
        delete vertex_map[idx];
        vertex_map.erase(idx);
        // make all edges point to the same face
        if (half_edge_map[DirectedEdge(u, v)]->face) {
            int face_id_1 = half_edge_map[DirectedEdge(u, v)]->face->face_id;
            for (size_t i = 0; i < faces_index[face_id_1].size(); ++i) {
                if (faces_index[face_id_1][i] == idx) {
                    faces_index[face_id_1].erase(faces_index[face_id_1].begin() + i);
                    break;
                }
            }
        }
        if (half_edge_map[DirectedEdge(v, u)]->face) {
            int face_id_2 = half_edge_map[DirectedEdge(v, u)]->face->face_id;
            for (size_t i = 0; i < faces_index[face_id_2].size(); ++i) {
                if (faces_index[face_id_2][i] == idx) {
                    faces_index[face_id_2].erase(faces_index[face_id_2].begin() + i);
                    break;
                }
            }
        }
        std::cout << "n=2 delete vertex end " << idx << std::endl;
        return;
    }
    if (!vert->isBoundary) {
        std::cout << "delete vertex , not boundary vertex=" << n << std::endl;
        // retain one face and delete other faces, delete all related edges
        HalfEdgeFace *face = nullptr;
        for (int i = n - 1; i >= 0; --i) {
            HalfEdgeEdge *tmp_edge = edge_set.at(i);
            HalfEdgeEdge *tmp_edge_pair = tmp_edge->pair;
            tmp_edge->next->prev = tmp_edge_pair->prev;
            tmp_edge_pair->prev->next = tmp_edge->next;
            if (i == n - 1) {
                face = tmp_edge->face;
                face->edge = tmp_edge->next;
            } else if (tmp_edge->next->face->face_id != face->face_id) {
                int face_id = tmp_edge->next->face->face_id;
                delete face_map[face_id];
                face_map.erase(face_id);
                faces_index[face_id].clear();
                for (auto it = material_group.begin(); it != material_group.end(); ++it) {
                    if (it->second.face_index.find(face_id) != it->second.face_index.end())
                        it->second.face_index.erase(face_id);
                }
                // face_index_usage.erase(face_id);
            }
            int u = tmp_edge->vertex->vertex_id;
            int v = tmp_edge_pair->vertex->vertex_id;
            // make vertex not point to a deleted edge
            tmp_edge->vertex->edge = tmp_edge->next;
            uint64_t e_id = MeshEdge::getEdgeId(u, v);
            half_edge_map.erase(DirectedEdge(u, v));
            half_edge_map.erase(DirectedEdge(v, u));
            delete tmp_edge;
            delete tmp_edge_pair;
            delete undirected_edge_map[e_id];
            undirected_edge_map.erase(e_id);
        }
        delete vertex_map[idx];
        vertex_map.erase(idx);
        // make all edges point to the same face
        HalfEdgeEdge *edge = face->edge;
        std::vector<int> new_vid;
        do {
            edge = edge->next;
            edge->face = face;
            new_vid.emplace_back(edge->vertex->vertex_id);
        } while (edge != face->edge);
        // faces_index
        faces_index[face->face_id].clear();
        faces_index[face->face_id] = new_vid;
    } else {
        if (!n) {
            delete vertex_map[idx];
            vertex_map.erase(idx);
        } else {
            std::cout << "not allow to delete boundary vertex" << std::endl;
        }
    }
    std::cout << "delete vertex end " << idx << std::endl;
}

void PolygonMesh::mirrorOnPlane(const PlaneSurface &plane) {
    std::unordered_map<int, int> mirror_idx;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        Eigen::Vector3f plane_pos = plane.normal * plane.distance;
        Eigen::Vector3f dir = it->second->position - plane_pos;
        float dist = plane.normal.dot(dir);
        Eigen::Vector3f opposite_pos = it->second->position - 2 * dist * plane.normal;
        int vert_id = addVertex(opposite_pos);
        mirror_idx[it->first] = vert_id;
    }
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        std::vector<int> f_idx;
        std::cout << "face=" << it->first << ",size=" << faces_index[it->first].size() << std::endl;
        for (auto idx = faces_index[it->first].rbegin(); idx != faces_index[it->first].rend(); ++idx) {
            if (mirror_idx.find(*idx) == mirror_idx.end()) {
                std::cout << "not find vertex=" << *idx << std::endl;
                continue;
            }
            f_idx.emplace_back(mirror_idx[*idx]);
        }
        for (auto &f : f_idx) {
            std::cout << "fidx=" << f << std::endl;
        }
        addFace(max_face_idx++, f_idx);
    }
    std::cout << "before finalize" << std::endl;
    meshFinalized();
    std::cout << "end finalize" << std::endl;
}

void PolygonMesh::mirrorOnPoint(const Eigen::Vector3f &point) {}

void PolygonMesh::generateLOD(int level) {
    int n = vertex_map.size();
    if (level >= n)
        return;
    for (int k = 0; k < level; ++k) {
        auto it = quadric_error.begin();
        if (it == quadric_error.end())
            break;
        Eigen::Vector3f newPos = it->first.newPos;
        std::cout << "u=" << it->first.u << ",v=" << it->first.v << std::endl;
        edgeContraction(it->first.u, it->first.v, newPos, it->second);
    }
}

void PolygonMesh::smooth(float lambda, int times) {
    std::unordered_map<int, HalfEdgeVertex *> newpos = vertex_map;
    for (int k = 0; k < times; ++k) {
        LaplaceBeltramiCompute();
        // int n = vertex_map.size();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            int i = it->first;
            if (!vertex_map[i]->isBoundary) {
                newpos[i]->position = vertex_map[i]->position + lambda * vertex_map[i]->curvate_direction;
                // cout<<newpos[j](0)<<" "<<newpos[j](1)<<"
                // "<<newpos[j](2)<<endl;
            }
        }
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            int i = it->first;
            if (!vertex_map[i]->isBoundary) {
                vertex_map[i]->position = newpos[i]->position;
            }
        }
    }
    ComputeVertexNormal();
}

void PolygonMesh::globalSmooth(int mode) {
    int boundry_count = 0;
    int index = 0;
    std::unordered_map<int, int> vertex_to_index;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (vertex_map[i]->isBoundary)
            ++boundry_count;
        else {
            vertex_to_index[i] = index;
            ++index;
        }
    }
    std::cout << "boundry num = " << boundry_count << std::endl;
    int sz = vertex_map.size() - boundry_count;
    Eigen::VectorXf delta_x = Eigen::VectorXf::Zero(sz);
    Eigen::VectorXf delta_y = Eigen::VectorXf::Zero(sz);
    Eigen::VectorXf delta_z = Eigen::VectorXf::Zero(sz);
    Eigen::SparseMatrix<float> L(sz, sz);

    std::vector<Eigen::Triplet<float>> coefficients;
    index = 0;
    std::map<std::pair<int, int>, float> L_value;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(i);
            int n = edge_set.size();
            for (int k = 0; k < n; ++k) {
                float wij = 1.0f / n;
                if (mode == CotangentWeight) {
                    HalfEdgeEdge *neighbor = edge_set.at(k)->pair->next;
                    Eigen::Vector3f right_vec = vertex_map[i]->position - edge_set.at(k)->next->vertex->position;
                    Eigen::Vector3f left_vec = vertex_map[i]->position - neighbor->vertex->position;
                    Eigen::Vector3f left_vec_pair = neighbor->next->vertex->position - neighbor->vertex->position;
                    Eigen::Vector3f right_vec_pair =
                        edge_set.at(k)->vertex->position - edge_set.at(k)->next->vertex->position;
                    float cos_alpha = left_vec.dot(left_vec_pair);
                    float cos_beta = right_vec.dot(right_vec_pair);
                    float sin_alpha = left_vec.cross(left_vec_pair).norm();
                    float sin_beta = right_vec.cross(right_vec_pair).norm();
                    wij = cos_alpha / sin_alpha + cos_beta / sin_beta;
                }
                L_value[std::pair<int, int>(index, index)] += wij;
                if (edge_set.at(k)->vertex->isBoundary) {
                    delta_x(index) += uv_map.position[edge_set.at(k)->vertex->vertex_id](0) * wij;
                    delta_y(index) += uv_map.position[edge_set.at(k)->vertex->vertex_id](1) * wij;
                    delta_z(index) += uv_map.position[edge_set.at(k)->vertex->vertex_id](2) * wij;
                } else {
                    int col = vertex_to_index[edge_set.at(k)->vertex->vertex_id];
                    L_value[std::pair<int, int>(index, col)] -= wij;
                }
            }
            ++index;
        }
    }

    for (auto it = L_value.begin(); it != L_value.end(); ++it) {
        float val = it->second;
        coefficients.emplace_back(Eigen::Triplet<float>(it->first.first, it->first.second, val));
    }
    L.setFromTriplets(coefficients.begin(), coefficients.end());
    Eigen::SparseLU<Eigen::SparseMatrix<float>> SolverSparse;
    SolverSparse.compute(L);
    Eigen::VectorXf vx = SolverSparse.solve(delta_x);
    Eigen::VectorXf vy = SolverSparse.solve(delta_y);
    Eigen::VectorXf vz = SolverSparse.solve(delta_z);

    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            index = vertex_to_index[i];
            Eigen::Vector3f newpos(vx(index), vy(index), vz(index));
            vertex_map[i]->position = newpos;
        } else {
            vertex_map[i]->position = uv_map.position[i];
        }
    }
    meshUpdate();
    // ComputeVertexNormal();
}

void PolygonMesh::smooth(int level, bool is_global) {
    if (is_global)
        globalSmooth(CotangentWeight);
    else
        smooth(0.01, level);
}

std::vector<HalfEdgeVertex *> PolygonMesh::getMeshBoundry(int index) {
    std::vector<HalfEdgeVertex *> vertex_set;
    HalfEdgeVertex *vertex = vertex_map[index];
    do {
        HalfEdgeEdge *edge = vertex->edge;
        while (edge->face != NULL) {
            edge = edge->pair->next;
        }
        vertex = edge->vertex;
        vertex_set.emplace_back(vertex);
    } while (vertex != vertex_map[index]);
    return vertex_set;
}

void PolygonMesh::getNeighbourEdges(std::vector<UndirectedEdge> &edge_pair) {
    std::unordered_set<UndirectedEdge, UndirectedEdge::Hash> edge_set;
    for (auto &edge : half_edge_map) {
        if (!edge.second->isBoundary && !edge.second->pair->isBoundary) {
            int u = edge.second->next->vertex->vertex_id;
            int v = edge.second->pair->next->vertex->vertex_id;
            UndirectedEdge e(u, v);
            if (edge_set.find(e) == edge_set.end()) {
                e.length = (vertex_map[e.u]->position - vertex_map[e.v]->position).norm();
                edge_set.insert(e);
                edge_pair.emplace_back(e);
            }
        }
    }
}

void PolygonMesh::findBoundries() {
    std::unordered_set<int> exist_boundry_vertex;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (vertex_map[i]->isBoundary && exist_boundry_vertex.find(i) == exist_boundry_vertex.end()) {
            Boundry tmp_boundry;
            HalfEdgeVertex *vertex = it->second;
            HalfEdgeEdge *edge = vertex->edge;
            if (!edge)
                continue;
            while (edge->face != NULL) {
                edge = edge->pair->next;
            }
            do {
                tmp_boundry.length += (edge->vertex->position - vertex->position).norm();
                vertex = edge->vertex;
                // vertex_map[vertex->vertex_id]->isBoundary = true;
                tmp_boundry.boundry.emplace_back(vertex->vertex_id);
                // cout<<"vert id="<<vertex->vertex_id<<endl;
                exist_boundry_vertex.insert(vertex->vertex_id);
                edge = edge->next;
            } while (vertex != it->second);
            boundries.emplace_back(tmp_boundry);
        }
    }
}

std::vector<int> PolygonMesh::findBoundryFromEndToEnd(int start, int end) {
    std::vector<int> bd;
    if (!vertex_map[start]->isBoundary || !vertex_map[end]->isBoundary) {
        std::cout << "start or end point is not boundry" << std::endl;
        return bd;
    }
    HalfEdgeVertex *vertex = vertex_map[start];
    HalfEdgeEdge *edge = vertex->edge;
    if (!edge) {
        std::cout << "start point has no edge" << std::endl;
        return bd;
    }
    std::vector<HalfEdgeEdge *> candidate_edge;
    do {
        if (edge->face == NULL)
            candidate_edge.emplace_back(edge);
        edge = edge->pair->next;
    } while (edge != vertex->edge);
    for (size_t i = 0; i < candidate_edge.size(); ++i) {
        edge = candidate_edge[i];
        bd.emplace_back(start);
        do {
            vertex = edge->vertex;
            bd.emplace_back(vertex->vertex_id);
            edge = edge->next;
            if (vertex->vertex_id == vertex_map[start]->vertex_id) {
                bd.clear();
                break;
            }
        } while (vertex->vertex_id != end);
        if (bd.size())
            break;
    }
    return bd;
}

Boundry PolygonMesh::getLongestBoundry() {
    float max_length = std::numeric_limits<float>::max();
    int max_index = 0;
    int size = boundries.size();
    // mesh has no boundry
    if (!size)
        return Boundry();
    for (int i = 0; i < size; ++i) {
        if (boundries[i].length < max_length) {
            max_index = i;
            max_length = boundries[i].length;
        }
    }
    return boundries[max_index];
}

void PolygonMesh::generateUVMap() {
    findBoundries();
    Boundry boundry = getLongestBoundry();
    int n = boundry.boundry.size();
    std::cout << "boundry=" << n << std::endl;
    if (!n) {
        VLogging.getLogger("Geometry").VWarning("PolygonMesh {} has no boundry, should be cut first", _name);
        return;
    }
    // Tutte algorithm with fix boundry (circle)
    uv_mapping.reset(new PolygonMesh(*this));
    float boundryLen = 0.0;
    std::vector<float> length;

    for (int i = 0; i < n; ++i) {
        int cur_pos = boundry.boundry[i];
        int next_pos = boundry.boundry[(i + 1) % n];
        HalfEdgeVertex *v0 = vertex_map[cur_pos];
        HalfEdgeVertex *v1 = vertex_map[next_pos];

        float len = (v1->position - v0->position).norm();
        boundryLen += len;
        length.emplace_back(boundryLen);
    }
    float radius = boundryLen / (2 * PI);
    float scale_value = 2 * PI / boundryLen;
    int k = length.size();

    for (int i = 0; i < k; ++i) {
        int idx = boundry.boundry[i];
        // float angle = length[i] * scale_value;
        float angle = length[i] / radius;
        // uv_mapping->uv_map.position[idx] = {0.5 + std::cos(angle) / 2.0, 0.5 - std::sin(angle) / 2.0, 0.0f};
        uv_mapping->uv_map.position[idx] = {radius * std::cos(angle), -radius * std::sin(angle), 0.0f};
        // uv_map.position[idx] = {0.5 + std::cos(angle) / 2.0, 0.5 - std::sin(angle) / 2.0, 0.0f};
    }
    // meshUpdate();
    uv_mapping->globalSmooth(CotangentWeight);
    // globalSmooth(CotangentWeight);
    // Efficient Bijective Parameterizations Section 5.1
    int size = max_vert_idx;
    Eigen::VectorXf gradient(size * 2);
    gradient.setZero();
    Eigen::VectorXf uv_coord(size * 2);
    for (auto it = uv_mapping->vertex_map.begin(); it != uv_mapping->vertex_map.end(); ++it) {
        uv_coord(2 * it->first, 0) = it->second->position.x();
        uv_coord(2 * it->first + 1, 0) = it->second->position.y();
    }
    float epsilon = boundryLen / (n * 8.0);
    float lambda_barrier = 1e-8;
    Eigen::MatrixXf Hessian(size * 2, size * 2);
    Hessian.setZero();
    float total_energy = 0.0;
    updateGradientAndHessian(Hessian, gradient, total_energy, size, true);
    firstOrderSolver(Hessian, gradient, uv_coord, total_energy, size);
    // updateGradientAndHessian(Hessian, gradient, total_energy, size);
    // secondOrderSolver(Hessian, gradient, uv_coord, total_energy, size);
    uv_mapping->meshUpdate();
    float width = uv_mapping->aabb.maxVertex().x() - uv_mapping->aabb.minVertex().x();
    float height = uv_mapping->aabb.maxVertex().y() - uv_mapping->aabb.minVertex().y();
    float uv_scale = width > height ? width : height;
    for (auto it = uv_mapping->vertex_map.begin(); it != uv_mapping->vertex_map.end(); ++it) {
        int i = it->first;
        float u_coord = (it->second->position.x() - uv_mapping->aabb.minVertex().x()) / uv_scale;
        float v_coord = (it->second->position.y() - uv_mapping->aabb.minVertex().y()) / uv_scale;
        // float u_coord = it->second->position.x();
        // float v_coord = it->second->position.y();
        vertex_map[i]->tex.x() = u_coord;
        vertex_map[i]->tex.y() = v_coord;
    }
    meshUpdate();
}

void PolygonMesh::updateGradientAndHessian(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, float &total_energy,
                                           int size, bool Hessain_mask) {
    total_energy = 0.0;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        Eigen::Vector3f p1 = vertex_map[faces_index[it->first][0]]->position;
        Eigen::Vector3f p2 = vertex_map[faces_index[it->first][1]]->position;
        Eigen::Vector3f p3 = vertex_map[faces_index[it->first][2]]->position;
        Eigen::Vector2f u1 = uv_mapping->vertex_map[faces_index[it->first][0]]->position.head<2>();
        Eigen::Vector2f u2 = uv_mapping->vertex_map[faces_index[it->first][1]]->position.head<2>();
        Eigen::Vector2f u3 = uv_mapping->vertex_map[faces_index[it->first][2]]->position.head<2>();
        Eigen::Vector3f U1 = uv_mapping->vertex_map[faces_index[it->first][0]]->position;
        Eigen::Vector3f U2 = uv_mapping->vertex_map[faces_index[it->first][1]]->position;
        Eigen::Vector3f U3 = uv_mapping->vertex_map[faces_index[it->first][2]]->position;
        // symmetric Dirichlet energy
        // (1 + sigma1^-2 + sigma2-2)(sigma1^2 + sigma2^2)
        float orig_area = Utils::triangleArea<3>(p1, p2, p3);
        float param_area = Utils::triangleArea<3>(U1, U2, U3);

        float detP = 2.0 * orig_area;
        float dotP = (p3 - p1).dot(p2 - p1);

        float term1 = 1.0 + pow(orig_area, 2.0) / pow(param_area, 2.0);
        float term2 =
            ((u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() + (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm()) /
                (4 * pow(orig_area, 2.0)) -
            ((u3 - u1).dot(u2 - u1) * (p3 - p1).dot(p2 - p1)) / (2 * pow(orig_area, 2.0));
        total_energy += term1 * term2;
        // cout<<"term1="<<term1<<",term2="<<term2<<endl;
        Eigen::Vector2f u2_minus_u3_rot90((u2 - u3).y(), -(u2 - u3).x());
        Eigen::Vector2f u3_minus_u1_rot90((u3 - u1).y(), -(u3 - u1).x());
        Eigen::Vector2f u1_minus_u2_rot90((u1 - u2).y(), -(u1 - u2).x());
        Eigen::Vector2f derive_u1_term1 = -pow(orig_area, 2.0) * u2_minus_u3_rot90 / pow(param_area, 3.0);
        Eigen::Vector2f derive_u2_term1 = -pow(orig_area, 2.0) * u3_minus_u1_rot90 / pow(param_area, 3.0);
        Eigen::Vector2f derive_u3_term1 = -pow(orig_area, 2.0) * u1_minus_u2_rot90 / pow(param_area, 3.0);
        float cot_theta1 = (p3 - p1).dot(p2 - p1) / (p2 - p1).cross(p3 - p1).norm();
        float cot_theta2 = (p3 - p2).dot(p1 - p2) / (p3 - p2).cross(p1 - p2).norm();
        float cot_theta3 = (p1 - p3).dot(p2 - p3) / (p1 - p3).cross(p2 - p3).norm();
        //        Vector2f derive_u1_term2 = -cot_theta2 * u3 - cot_theta3 * u2 + (cot_theta2 + cot_theta3) * u1;
        //        Vector2f derive_u2_term2 = -cot_theta3 * u1 - cot_theta1 * u3 + (cot_theta3 + cot_theta1) * u2;
        //        Vector2f derive_u3_term2 = -cot_theta2 * u1 - cot_theta1 * u2 + (cot_theta2 + cot_theta1) * u3;
        Eigen::Vector2f derive_u1_term2 = (-(u3 - u1) * (p2 - p1).squaredNorm() - (u2 - u1) * (p3 - p1).squaredNorm() -
                                           (2 * u1 - u2 - u3) * (p2 - p1).dot(p3 - p1)) /
                                          (2 * pow(orig_area, 2.0));
        Eigen::Vector2f derive_u2_term2 =
            ((u2 - u1) * (p3 - p1).squaredNorm() - (u3 - u1) * (p2 - p1).dot(p3 - p1)) / (2 * pow(orig_area, 2.0));
        Eigen::Vector2f derive_u3_term2 =
            ((u3 - u1) * (p2 - p1).squaredNorm() - (u2 - u1) * (p2 - p1).dot(p3 - p1)) / (2 * pow(orig_area, 2.0));
        Eigen::Vector2f derive_u1 = derive_u1_term1 * term2 + derive_u1_term2 * term1;
        Eigen::Vector2f derive_u2 = derive_u2_term1 * term2 + derive_u2_term2 * term1;
        Eigen::Vector2f derive_u3 = derive_u3_term1 * term2 + derive_u3_term2 * term1;
        gradient(2 * faces_index[it->first][0], 0) += derive_u1.x();
        gradient(2 * faces_index[it->first][0] + 1, 0) += derive_u1.y();
        gradient(2 * faces_index[it->first][1], 0) += derive_u2.x();
        gradient(2 * faces_index[it->first][1] + 1, 0) += derive_u2.y();
        gradient(2 * faces_index[it->first][2], 0) += derive_u3.x();
        gradient(2 * faces_index[it->first][2] + 1, 0) += derive_u3.y();
        if (!Hessain_mask) {
            std::cout << "calcu hessian" << std::endl;
            // calculate Hessian
            Eigen::Matrix2f h_hessian = Eigen::Matrix2f::Identity();
            float alpha = (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm() +
                          (u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() - 8 * param_area * orig_area -
                          2 * (u2 - u1).dot(u3 - u1) * (p2 - p1).dot(p3 - p1);
            float beta = (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm() +
                         (u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() + 8 * param_area * orig_area -
                         2 * (u2 - u1).dot(u3 - u1) * (p2 - p1).dot(p3 - p1);
            float sigma1 = (sqrt(alpha) + sqrt(beta)) / (4 * orig_area);
            float sigma2 = (sqrt(alpha) - sqrt(beta)) / (4 * orig_area);
            h_hessian(0, 0) = 2.0 + 6.0 / pow(sigma1, 4.0);
            h_hessian(1, 1) = 2.0 + 6.0 / pow(sigma2, 4.0);
            Eigen::MatrixXf gi(2, 2 * size);
            gi.setZero();
            Eigen::Vector2f alpha_derive_u1 =
                2 * ((u1 - u2) * (p3 - p1).squaredNorm() + (u1 - u3) * (p2 - p1).squaredNorm() +
                     2 * orig_area * u2_minus_u3_rot90 - (2 * u1 - u2 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f alpha_derive_u2 =
                2 * (-(u1 - u2) * (p3 - p1).squaredNorm() + 2 * orig_area * u3_minus_u1_rot90 +
                     (u1 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f alpha_derive_u3 =
                2 * (-(u1 - u3) * (p2 - p1).squaredNorm() + 2 * orig_area * u1_minus_u2_rot90 +
                     (u1 - u2) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f beta_derive_u1 =
                2 * ((u1 - u2) * (p3 - p1).squaredNorm() + (u1 - u3) * (p2 - p1).squaredNorm() -
                     2 * orig_area * u2_minus_u3_rot90 - (2 * u1 - u2 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f beta_derive_u2 =
                2 * (-(u1 - u2) * (p3 - p1).squaredNorm() - 2 * orig_area * u3_minus_u1_rot90 +
                     (u1 - u3) * (p2 - p1).dot(p3 - p1));
            Eigen::Vector2f beta_derive_u3 =
                2 * (-(u1 - u3) * (p2 - p1).squaredNorm() - 2 * orig_area * u1_minus_u2_rot90 +
                     (u1 - u2) * (p2 - p1).dot(p3 - p1));
            gi(0, 2 * faces_index[it->first][0]) = alpha_derive_u1.x() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][0] + 1) = alpha_derive_u1.y() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][1]) = alpha_derive_u2.x() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][1] + 1) = alpha_derive_u2.y() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][2]) = alpha_derive_u3.x() / (8 * orig_area * sqrt(alpha));
            gi(0, 2 * faces_index[it->first][2] + 1) = alpha_derive_u3.y() / (8 * orig_area * sqrt(alpha));

            gi(0, 2 * faces_index[it->first][0]) += beta_derive_u1.x() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][0] + 1) += beta_derive_u1.y() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][1]) += beta_derive_u2.x() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][1] + 1) += beta_derive_u2.y() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][2]) += beta_derive_u3.x() / (8 * orig_area * sqrt(beta));
            gi(0, 2 * faces_index[it->first][2] + 1) += beta_derive_u3.y() / (8 * orig_area * sqrt(beta));

            gi(1, 2 * faces_index[it->first][0]) = alpha_derive_u1.x() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][0] + 1) = alpha_derive_u1.y() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][1]) = alpha_derive_u2.x() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][1] + 1) = alpha_derive_u2.y() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][2]) = alpha_derive_u3.x() / (8 * orig_area * sqrt(alpha));
            gi(1, 2 * faces_index[it->first][2] + 1) = alpha_derive_u3.y() / (8 * orig_area * sqrt(alpha));

            gi(1, 2 * faces_index[it->first][0]) -= beta_derive_u1.x() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][0] + 1) -= beta_derive_u1.y() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][1]) -= beta_derive_u2.x() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][1] + 1) -= beta_derive_u2.y() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][2]) -= beta_derive_u3.x() / (8 * orig_area * sqrt(beta));
            gi(1, 2 * faces_index[it->first][2] + 1) -= beta_derive_u3.y() / (8 * orig_area * sqrt(beta));

            Hessian += gi.transpose() * h_hessian * gi;

            float h_derive_sigma1 = 2 * sigma1 - 2.0 / std::pow(sigma1, 3.0);
            float h_derive_sigma2 = 2 * sigma2 - 2.0 / std::pow(sigma2, 3.0);
            // u1_derive_u1 2
            float alpha_derive_u1x_du1x =
                (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(alpha) -
                 alpha_derive_u1.x() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) /
                alpha;
            float alpha_derive_u1y_du1y =
                (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(alpha) -
                 alpha_derive_u1.y() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) /
                alpha;

            float beta_derive_u1x_du1x = (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(beta) -
                                          beta_derive_u1.x() * beta_derive_u1.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u1y_du1y = (((p3 - p1).squaredNorm() + (p2 - p1).squaredNorm() - 2 * dotP) * sqrt(beta) -
                                          beta_derive_u1.y() * beta_derive_u1.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u1_derive_u2 2
            float alpha_derive_u1x_du2x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.x() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u1x_du2y =
                (-detP * sqrt(alpha) - alpha_derive_u1.x() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du2x =
                (detP * sqrt(alpha) - alpha_derive_u1.y() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du2y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.y() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u1x_du2x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.x() * beta_derive_u2.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u1x_du2y =
                (detP * sqrt(beta) - beta_derive_u1.x() * beta_derive_u2.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du2x =
                (-detP * sqrt(beta) - beta_derive_u1.y() * beta_derive_u2.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du2y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.y() * beta_derive_u2.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u1_derive_u3 2
            float alpha_derive_u1x_du3x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.x() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u1x_du3y =
                (detP * sqrt(alpha) - alpha_derive_u1.x() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du3x =
                (-detP * sqrt(alpha) - alpha_derive_u1.y() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u1y_du3y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u1.y() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u1x_du3x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.x() * beta_derive_u3.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u1x_du3y =
                (-detP * sqrt(beta) - beta_derive_u1.x() * beta_derive_u3.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du3x =
                (detP * sqrt(beta) - beta_derive_u1.y() * beta_derive_u3.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u1y_du3y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u1.y() * beta_derive_u3.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u2_derive_u1 2
            float alpha_derive_u2x_du1x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u2.x() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u2x_du1y =
                (detP * sqrt(alpha) - alpha_derive_u2.x() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du1x =
                (-detP * sqrt(alpha) - alpha_derive_u2.y() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du1y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u2.y() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u2x_du1x = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u2.x() * beta_derive_u1.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u2x_du1y =
                (-detP * sqrt(beta) - beta_derive_u2.x() * beta_derive_u1.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du1x =
                (detP * sqrt(beta) - beta_derive_u2.y() * beta_derive_u1.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du1y = ((-(p3 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u2.y() * beta_derive_u1.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u2_derive_u2 2
            float alpha_derive_u2x_du2x = (((p3 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u2.x() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u2y_du2y = (((p3 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u2.y() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u2x_du2x = (((p3 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u2.x() * beta_derive_u2.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u2y_du2y = (((p3 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u2.y() * beta_derive_u2.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u2_derive_u3 2
            float alpha_derive_u2x_du3x =
                ((-dotP) * sqrt(alpha) - alpha_derive_u2.x() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2x_du3y =
                (-detP * sqrt(alpha) - alpha_derive_u2.x() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du3x =
                (detP * sqrt(alpha) - alpha_derive_u2.y() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u2y_du3y =
                ((-dotP) * sqrt(alpha) - alpha_derive_u2.y() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) / alpha;

            float beta_derive_u2x_du3x =
                ((dotP)*sqrt(beta) - beta_derive_u2.x() * beta_derive_u3.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2x_du3y =
                (detP * sqrt(beta) - beta_derive_u2.x() * beta_derive_u3.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du3x =
                (-detP * sqrt(beta) - beta_derive_u2.y() * beta_derive_u3.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u2y_du3y =
                ((dotP)*sqrt(beta) - beta_derive_u2.y() * beta_derive_u3.y() / (4.0 * sqrt(beta))) / beta;
            // u3_derive_u1 2
            float alpha_derive_u3x_du1x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u3.x() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u3x_du1y =
                (-detP * sqrt(alpha) - alpha_derive_u3.x() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du1x =
                (detP * sqrt(alpha) - alpha_derive_u3.y() * alpha_derive_u1.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du1y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(alpha) -
                                           alpha_derive_u3.y() * alpha_derive_u1.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u3x_du1x = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u3.x() * beta_derive_u1.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u3x_du1y =
                (detP * sqrt(beta) - beta_derive_u3.x() * beta_derive_u1.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du1x =
                (-detP * sqrt(beta) - beta_derive_u3.y() * beta_derive_u1.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du1y = ((-(p2 - p1).squaredNorm() + dotP) * sqrt(beta) -
                                          beta_derive_u3.y() * beta_derive_u1.y() / (4.0 * sqrt(beta))) /
                                         beta;
            // u3_derive_u2 2
            float alpha_derive_u3x_du2x =
                ((-dotP) * sqrt(alpha) - alpha_derive_u3.x() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3x_du2y =
                (detP * sqrt(alpha) - alpha_derive_u3.x() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du2x =
                (-detP * sqrt(alpha) - alpha_derive_u3.y() * alpha_derive_u2.x() / (4.0 * sqrt(alpha))) / alpha;
            float alpha_derive_u3y_du2y =
                ((-dotP) * sqrt(alpha) - alpha_derive_u3.y() * alpha_derive_u2.y() / (4.0 * sqrt(alpha))) / alpha;

            float beta_derive_u3x_du2x =
                ((-dotP) * sqrt(beta) - beta_derive_u3.x() * beta_derive_u2.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3x_du2y =
                (-detP * sqrt(beta) - beta_derive_u3.x() * beta_derive_u2.y() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du2x =
                (detP * sqrt(beta) - beta_derive_u3.y() * beta_derive_u2.x() / (4.0 * sqrt(beta))) / beta;
            float beta_derive_u3y_du2y =
                ((-dotP) * sqrt(beta) - beta_derive_u3.y() * beta_derive_u2.y() / (4.0 * sqrt(beta))) / beta;
            // u3_derive_u3 2
            float alpha_derive_u3x_du3x = (((p2 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u3.x() * alpha_derive_u3.x() / (4.0 * sqrt(alpha))) /
                                          alpha;
            float alpha_derive_u3y_du3y = (((p2 - p1).squaredNorm()) * sqrt(alpha) -
                                           alpha_derive_u3.y() * alpha_derive_u3.y() / (4.0 * sqrt(alpha))) /
                                          alpha;

            float beta_derive_u3x_du3x = (((p2 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u3.x() * beta_derive_u3.x() / (4.0 * sqrt(beta))) /
                                         beta;
            float beta_derive_u3y_du3y = (((p2 - p1).squaredNorm()) * sqrt(beta) -
                                          beta_derive_u3.y() * beta_derive_u3.y() / (4.0 * sqrt(beta))) /
                                         beta;
            if (h_derive_sigma1 > 0) {
                Eigen::MatrixXf g_pos_Hessian(size * 2, size * 2);
                g_pos_Hessian.setZero();
                // u1_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u1x_du1x + beta_derive_u1x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u1y_du1y + beta_derive_u1y_du1y) / (2.0 * detP);
                // u1_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1x_du2x + beta_derive_u1x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1x_du2y + beta_derive_u1x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1y_du2x + beta_derive_u1y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1y_du2y + beta_derive_u1y_du2y) / (2.0 * detP);
                // u1_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1x_du3x + beta_derive_u1x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1x_du3y + beta_derive_u1x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1y_du3x + beta_derive_u1y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1y_du3y + beta_derive_u1y_du3y) / (2.0 * detP);
                // u2_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2x_du1x + beta_derive_u2x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2x_du1y + beta_derive_u2x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2y_du1x + beta_derive_u2y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2y_du1y + beta_derive_u2y_du1y) / (2.0 * detP);
                // u2_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u2x_du2x + beta_derive_u2x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u2y_du2y + beta_derive_u2y_du2y) / (2.0 * detP);
                // u2_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2x_du3x + beta_derive_u2x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2x_du3y + beta_derive_u2x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2y_du3x + beta_derive_u2y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2y_du3y + beta_derive_u2y_du3y) / (2.0 * detP);
                // u3_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3x_du1x + beta_derive_u3x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3x_du1y + beta_derive_u3x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3y_du1x + beta_derive_u3y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3y_du1y + beta_derive_u3y_du1y) / (2.0 * detP);
                // u3_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3x_du2x + beta_derive_u3x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3x_du2y + beta_derive_u3x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3y_du2x + beta_derive_u3y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3y_du2y + beta_derive_u3y_du2y) / (2.0 * detP);
                // u3_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u3x_du3x + beta_derive_u3x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u3y_du3y + beta_derive_u3y_du3y) / (2.0 * detP);
                Hessian += h_derive_sigma1 * g_pos_Hessian;
            }
            if (h_derive_sigma2 > 0) {
                Eigen::MatrixXf g_pos_Hessian(size * 2, size * 2);
                g_pos_Hessian.setZero();
                // u1_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u1x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u1y_du1y) / (2.0 * detP);
                // u1_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u1y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u1y_du2y) / (2.0 * detP);
                // u1_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u1y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u1y_du3y) / (2.0 * detP);
                // u2_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u2y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u2y_du1y) / (2.0 * detP);
                // u2_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u2x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u2y_du2y) / (2.0 * detP);
                // u2_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2x_du3y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2]) =
                    (alpha_derive_u2y_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u2y_du3y) / (2.0 * detP);
                // u3_derive_u1 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3x_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3x_du1y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0]) =
                    (alpha_derive_u3y_du1x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0] + 1) =
                    (alpha_derive_u3y_du1y) / (2.0 * detP);
                // u3_derive_u2 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3x_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3x_du2y) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1]) =
                    (alpha_derive_u3y_du2x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1] + 1) =
                    (alpha_derive_u3y_du2y) / (2.0 * detP);
                // u3_derive_u3 2
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2]) =
                    (alpha_derive_u3x_du3x) / (2.0 * detP);
                g_pos_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2] + 1) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2]) = 0.0;
                g_pos_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2] + 1) =
                    (alpha_derive_u3y_du3y) / (2.0 * detP);
                Hessian += h_derive_sigma2 * g_pos_Hessian;
            } else {
                Eigen::MatrixXf g_neg_Hessian(size * 2, size * 2);
                g_neg_Hessian.setZero();
                // u1_derive_u1 2
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0]) =
                    (-beta_derive_u1x_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][0] + 1) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0]) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u1y_du1y) / (2.0 * detP);
                // u1_derive_u2 2
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1]) =
                    (-beta_derive_u1x_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u1x_du2y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1]) =
                    (-beta_derive_u1y_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u1y_du2y) / (2.0 * detP);
                // u1_derive_u3 2
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2]) =
                    (-beta_derive_u1x_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0], 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u1x_du3y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2]) =
                    (-beta_derive_u1y_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][0] + 1, 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u1y_du3y) / (2.0 * detP);
                // u2_derive_u1 2
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0]) =
                    (-beta_derive_u2x_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u2x_du1y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0]) =
                    (-beta_derive_u2y_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u2y_du1y) / (2.0 * detP);
                // u2_derive_u2 2
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1]) =
                    (-beta_derive_u2x_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][1] + 1) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1]) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u2y_du2y) / (2.0 * detP);
                // u2_derive_u3 2
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2]) =
                    (-beta_derive_u2x_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1], 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u2x_du3y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2]) =
                    (-beta_derive_u2y_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][1] + 1, 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u2y_du3y) / (2.0 * detP);
                // u3_derive_u1 2
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0]) =
                    (-beta_derive_u3x_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u3x_du1y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0]) =
                    (-beta_derive_u3y_du1x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][0] + 1) =
                    (-beta_derive_u3y_du1y) / (2.0 * detP);
                // u3_derive_u2 2
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1]) =
                    (-beta_derive_u3x_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u3x_du2y) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1]) =
                    (-beta_derive_u3y_du2x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][1] + 1) =
                    (-beta_derive_u3y_du2y) / (2.0 * detP);
                // u3_derive_u3 2
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2]) =
                    (-beta_derive_u3x_du3x) / (2.0 * detP);
                g_neg_Hessian(2 * faces_index[it->first][2], 2 * faces_index[it->first][2] + 1) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2]) = 0.0;
                g_neg_Hessian(2 * faces_index[it->first][2] + 1, 2 * faces_index[it->first][2] + 1) =
                    (-beta_derive_u3y_du3y) / (2.0 * detP);
                Hessian += h_derive_sigma2 * g_neg_Hessian;
            }
        }
    }
    std::cout << "energy1=" << total_energy << std::endl;
    //    for (int i = 0; i < n; ++i) {
    //        int cur_pos = boundry.boundry[i];
    //        int next_pos = boundry.boundry[(i + 1) % n];
    //        // boundry barrier function
    //        float E_ev = 0;
    //        float edge_len = (uv_mapping->vertex_map[cur_pos]->position -
    //        uv_mapping->vertex_map[next_pos]->position).norm(); for(int j = 0; j < n; ++j) {
    //            if(j != cur_pos && j != next_pos) {
    //                float tmp = ((uv_mapping->vertex_map[cur_pos]->position -
    //                uv_mapping->vertex_map[j]->position).norm() +
    //                        (uv_mapping->vertex_map[next_pos]->position - uv_mapping->vertex_map[j]->position).norm()
    //                        - edge_len) / 2.0;
    //                float energy = pow(std::max(epsilon / tmp - 1.0, 0.0), 2.0);
    //                if (abs(energy) > 1e-4) {
    //                    float dist1 = (uv_mapping->vertex_map[cur_pos]->position -
    //                    uv_mapping->vertex_map[j]->position).norm(); float dist2 =
    //                    (uv_mapping->vertex_map[next_pos]->position - uv_mapping->vertex_map[j]->position).norm();
    //                    gradient(2 * cur_pos, 0) += (epsilon / energy - 1.0) * (1.0 / dist1 - 1.0 / edge_len) / 2.0;
    //                    gradient(2 * cur_pos + 1, 0) += (epsilon / energy - 1.0) * (1.0 / dist1 - 1.0 / edge_len)
    //                    / 2.0; gradient(2 * next_pos, 0) += (epsilon / energy - 1.0) * (1.0 / dist2 + 1.0 / edge_len)
    //                    / 2.0; gradient(2 * next_pos + 1, 0) += (epsilon / energy - 1.0) * (1.0 / dist2 + 1.0 /
    //                    edge_len) / 2.0; gradient(2 * j, 0) += -(epsilon / energy - 1.0) * (1.0 / dist1 + 1.0 / dist2)
    //                    / 2.0; gradient(2 * j + 1, 0) += -(epsilon / energy - 1.0) * (1.0 / dist1 + 1.0 / dist2)
    //                    / 2.0;
    //                }
    //                E_ev += energy;
    //            }
    //        }
    //        total_energy += lambda_barrier * E_ev;
    //    }
}

void PolygonMesh::firstOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                                   float total_energy, int size) {
    // L-BFGS algorithm
    int M = 10;
    int iter = 1;
    std::deque<Eigen::VectorXf> s_k;
    std::deque<Eigen::VectorXf> y_k;
    std::deque<float> rou_k;
    std::vector<float> alpha_k(M);
    Eigen::VectorXf r = gradient;
    float error = 1e-4;
    float prev_energy = 0.0f;
    float energy_gap = total_energy - prev_energy;
    while (total_energy > 100 && iter < 10000) {
        // while(gradient.norm() > error || energy_gap > error || iter < 3) {
        std::cout << energy_gap << "," << gradient.norm() << std::endl;
        Eigen::VectorXf pk = -r;
        Eigen::VectorXf prev_gradient = gradient;
        prev_energy = total_energy;
        float tmax = 100.0;
        float alpha = 0.9;
        // find suitable step
        bool flip = false;
        for (auto it = face_map.begin(); it != face_map.end(); ++it) {
            Eigen::Vector2f u1 = uv_mapping->vertex_map[faces_index[it->first][0]]->position.head<2>();
            Eigen::Vector2f u2 = uv_mapping->vertex_map[faces_index[it->first][1]]->position.head<2>();
            Eigen::Vector2f u3 = uv_mapping->vertex_map[faces_index[it->first][2]]->position.head<2>();
            Eigen::Vector2f v1 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
            Eigen::Vector2f v2 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
            Eigen::Vector2f v3 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
            Eigen::Matrix2f mat;
            mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
            if (mat.determinant() < 0)
                std::cout << "flipped=" << mat.determinant() << ",face=" << it->first << std::endl;

            float a = (v3.y() - v1.y()) * (v2.x() - v1.x()) - (v3.x() - v1.x()) * (v2.y() - v1.y());
            float c = (u2.x() - u1.x()) * (u3.y() - u1.y()) - (u2.y() - u1.y()) * (u3.x() - u1.x());
            float b = (u2.x() - u1.x()) * (v3.y() - v1.y()) + (u3.y() - u1.y()) * (v2.x() - v1.x()) -
                      ((u2.y() - u1.y()) * (v3.x() - v1.x()) + (u3.x() - u1.x()) * (v2.y() - v1.y()));
            float delta = pow(b, 2.0) - 4.0 * a * c;
            if (delta < 0)
                continue;
            float root_1 = (-b - sqrt(delta)) / (2.0 * a);
            float root_2 = (-b + sqrt(delta)) / (2.0 * a);
            float left = root_1 < root_2 ? root_1 : root_2;
            float right = root_1 > root_2 ? root_1 : root_2;
            // cout<<"a="<<a<<", b="<<b<<", c="<<c<<endl;
            // cout<<"delta="<<delta<<",root="<<left<<", "<<right<<endl;
            float candidate_t = (left > 0) ? left : right;
            if (candidate_t <= 0.0)
                continue;
            if (candidate_t < tmax)
                tmax = candidate_t;
        }
        std::cout << "tmax=" << tmax << std::endl;
        tmax *= alpha;
        do {
            total_energy = 0.0f;
            Eigen::VectorXf tmp_coord_uv = uv_coord + tmax * pk;
            flip = false;
            for (auto it = face_map.begin(); it != face_map.end(); ++it) {
                Eigen::Vector3f p1 = vertex_map[faces_index[it->first][0]]->position;
                Eigen::Vector3f p2 = vertex_map[faces_index[it->first][1]]->position;
                Eigen::Vector3f p3 = vertex_map[faces_index[it->first][2]]->position;
                Eigen::Vector2f u1 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][0], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f u2 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][1], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f u3 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][2], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Vector3f U1 = Eigen::Vector3f(u1.x(), u1.y(), 0.0);
                Eigen::Vector3f U2 = Eigen::Vector3f(u2.x(), u2.y(), 0.0);
                Eigen::Vector3f U3 = Eigen::Vector3f(u3.x(), u3.y(), 0.0);
                Eigen::Vector2f v1 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f v2 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f v3 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Matrix2f mat;
                mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
                // cout<<"mat="<<mat<<endl;
                // symmetric Dirichlet energy
                // (1 + sigma1^-2 + sigma2-2)(sigma1^2 + sigma2^2)
                float orig_area = Utils::triangleArea<3>(p1, p2, p3);
                float param_area = Utils::triangleArea<3>(U1, U2, U3);
                float term1 = 1.0 + pow(orig_area, 2.0) / pow(param_area, 2.0);
                float term2 = ((u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() +
                               (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm()) /
                                  (4 * pow(orig_area, 2.0)) -
                              ((u3 - u1).dot(u2 - u1) * (p3 - p1).dot(p2 - p1)) / (2 * pow(orig_area, 2.0));
                // cout<<"param_area="<<param_area<<",det="<<mat.determinant()<<endl;
                total_energy += term1 * term2;
                if (mat.determinant() <= 0.0 || isnan(mat.determinant())) {
                    flip = true;
                    break;
                }
            }
            energy_gap = total_energy - prev_energy;
            if (energy_gap > 0.0 || flip)
                tmax *= alpha;
            if (!flip)
                std::cout << "find energy=" << total_energy << std::endl;
            if (tmax < 1e-44) {
                break;
            }
        } while (energy_gap > 0.0 || flip);
        std::cout << "find t=" << tmax << std::endl;
        if (tmax < 1e-44) {
            break;
        }
        uv_coord += tmax * pk;
        alpha = tmax;
        for (auto it = uv_mapping->vertex_map.begin(); it != uv_mapping->vertex_map.end(); ++it) {
            uv_mapping->vertex_map[it->first]->position =
                Eigen::Vector3f(uv_coord(2 * it->first, 0), uv_coord(2 * it->first + 1, 0), 0.0);
        }
        total_energy = 0.0;
        gradient.setZero();
        Hessian.setZero();
        updateGradientAndHessian(Hessian, gradient, total_energy, size, true);
        s_k.emplace_back(alpha * pk);
        if ((gradient - prev_gradient).norm() < 1e-6) {
            for (int i = 0; i < size * 2; ++i)
                gradient(i, 0) = gradient(i, 0) - 1e-6;
        }
        y_k.emplace_back(gradient - prev_gradient);

        rou_k.emplace_back(1.0 / ((gradient - prev_gradient).transpose() * (alpha * pk)));
        int store_num = s_k.size();
        if (store_num > M) {
            s_k.pop_front();
            y_k.pop_front();
            rou_k.pop_front();
        }
        int bound = iter;
        int inc = 0;
        if (iter > M) {
            inc = iter - M;
            bound = M;
        }
        Eigen::VectorXf q = gradient;
        for (int i = bound - 1; i >= 0; --i) {
            alpha_k[i] = rou_k[i] * s_k[i].transpose() * q;
            q = q - alpha_k[i] * y_k[i];
        }
        r = q * ((s_k[bound - 1].transpose() * y_k[bound - 1]) / (y_k[bound - 1].transpose() * y_k[bound - 1]));

        for (int i = 0; i < bound; ++i) {
            r = r + s_k[i] * (alpha_k[i] - rou_k[i] * y_k[i].transpose() * r);
        }
        ++iter;
        energy_gap = total_energy - prev_energy;
    }
}

void PolygonMesh::secondOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                                    float total_energy, int size) {
    // CM algorithm
    int iter = 1;
    Eigen::VectorXf r = gradient;
    float error = 1e-4;
    float prev_energy = 0.0f;
    float energy_gap = total_energy - prev_energy;
    while (total_energy > 100 && iter < 100) {
        // while(gradient.norm() > error || energy_gap > error || iter < 3) {
        std::cout << energy_gap << "," << gradient.norm() << std::endl;
        Eigen::VectorXf pk = -Hessian.inverse() * gradient;
        Eigen::VectorXf prev_gradient = gradient;
        prev_energy = total_energy;
        float tmax = 100.0;
        float alpha = 0.9;
        // find suitable step
        bool flip = false;
        for (auto it = face_map.begin(); it != face_map.end(); ++it) {
            Eigen::Vector2f u1 = uv_mapping->vertex_map[faces_index[it->first][0]]->position.head<2>();
            Eigen::Vector2f u2 = uv_mapping->vertex_map[faces_index[it->first][1]]->position.head<2>();
            Eigen::Vector2f u3 = uv_mapping->vertex_map[faces_index[it->first][2]]->position.head<2>();
            Eigen::Vector2f v1 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
            Eigen::Vector2f v2 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
            Eigen::Vector2f v3 =
                Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
            Eigen::Matrix2f mat;
            mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
            if (mat.determinant() < 0)
                std::cout << "flipped=" << mat.determinant() << ",face=" << it->first << std::endl;

            float a = (v3.y() - v1.y()) * (v2.x() - v1.x()) - (v3.x() - v1.x()) * (v2.y() - v1.y());
            float c = (u2.x() - u1.x()) * (u3.y() - u1.y()) - (u2.y() - u1.y()) * (u3.x() - u1.x());
            float b = (u2.x() - u1.x()) * (v3.y() - v1.y()) + (u3.y() - u1.y()) * (v2.x() - v1.x()) -
                      ((u2.y() - u1.y()) * (v3.x() - v1.x()) + (u3.x() - u1.x()) * (v2.y() - v1.y()));
            float delta = pow(b, 2.0) - 4.0 * a * c;
            if (delta < 0)
                continue;
            float root_1 = (-b - sqrt(delta)) / (2.0 * a);
            float root_2 = (-b + sqrt(delta)) / (2.0 * a);
            float left = root_1 < root_2 ? root_1 : root_2;
            float right = root_1 > root_2 ? root_1 : root_2;
            // cout<<"a="<<a<<", b="<<b<<", c="<<c<<endl;
            // cout<<"delta="<<delta<<",root="<<left<<", "<<right<<endl;
            float candidate_t = (left > 0) ? left : right;
            if (candidate_t <= 0.0)
                continue;
            if (candidate_t < tmax)
                tmax = candidate_t;
        }
        std::cout << "tmax=" << tmax << std::endl;
        tmax *= alpha;
        do {
            total_energy = 0.0f;
            Eigen::VectorXf tmp_coord_uv = uv_coord + tmax * pk;
            flip = false;
            for (auto it = face_map.begin(); it != face_map.end(); ++it) {
                Eigen::Vector3f p1 = vertex_map[faces_index[it->first][0]]->position;
                Eigen::Vector3f p2 = vertex_map[faces_index[it->first][1]]->position;
                Eigen::Vector3f p3 = vertex_map[faces_index[it->first][2]]->position;
                Eigen::Vector2f u1 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][0], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f u2 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][1], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f u3 = Eigen::Vector2f(tmp_coord_uv(2 * faces_index[it->first][2], 0),
                                                     tmp_coord_uv(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Vector3f U1 = Eigen::Vector3f(u1.x(), u1.y(), 0.0);
                Eigen::Vector3f U2 = Eigen::Vector3f(u2.x(), u2.y(), 0.0);
                Eigen::Vector3f U3 = Eigen::Vector3f(u3.x(), u3.y(), 0.0);
                Eigen::Vector2f v1 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][0], 0), pk(2 * faces_index[it->first][0] + 1, 0));
                Eigen::Vector2f v2 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][1], 0), pk(2 * faces_index[it->first][1] + 1, 0));
                Eigen::Vector2f v3 =
                    Eigen::Vector2f(pk(2 * faces_index[it->first][2], 0), pk(2 * faces_index[it->first][2] + 1, 0));
                Eigen::Matrix2f mat;
                mat << u2.x() - u1.x(), u2.y() - u1.y(), u3.x() - u1.x(), u3.y() - u1.y();
                // cout<<"mat="<<mat<<endl;
                // symmetric Dirichlet energy
                // (1 + sigma1^-2 + sigma2-2)(sigma1^2 + sigma2^2)
                float orig_area = Utils::triangleArea<3>(p1, p2, p3);
                float param_area = Utils::triangleArea<3>(U1, U2, U3);
                float term1 = 1.0 + pow(orig_area, 2.0) / pow(param_area, 2.0);
                float term2 = ((u3 - u1).squaredNorm() * (p2 - p1).squaredNorm() +
                               (u2 - u1).squaredNorm() * (p3 - p1).squaredNorm()) /
                                  (4 * pow(orig_area, 2.0)) -
                              ((u3 - u1).dot(u2 - u1) * (p3 - p1).dot(p2 - p1)) / (2 * pow(orig_area, 2.0));
                // cout<<"param_area="<<param_area<<",det="<<mat.determinant()<<endl;
                total_energy += term1 * term2;
                if (mat.determinant() <= 0.0 || isnan(mat.determinant())) {
                    flip = true;
                    break;
                }
            }
            energy_gap = total_energy - prev_energy;
            if (energy_gap > 0.0 || flip)
                tmax *= alpha;
            if (!flip)
                std::cout << "find energy=" << total_energy << std::endl;
            if (tmax < 1e-44) {
                break;
            }
        } while (energy_gap > 0.0 || flip);
        std::cout << "find t=" << tmax << std::endl;
        if (tmax < 1e-44) {
            break;
        }
        uv_coord += tmax * pk;
        alpha = tmax;
        for (auto it = uv_mapping->vertex_map.begin(); it != uv_mapping->vertex_map.end(); ++it) {
            uv_mapping->vertex_map[it->first]->position =
                Eigen::Vector3f(uv_coord(2 * it->first, 0), uv_coord(2 * it->first + 1, 0), 0.0);
        }
        total_energy = 0.0;
        gradient.setZero();
        Hessian.setZero();
        updateGradientAndHessian(Hessian, gradient, total_energy, size);
        ++iter;
        energy_gap = total_energy - prev_energy;
    }
}

void PolygonMesh::getUVMap(int mode) {
    std::vector<HalfEdgeVertex *> vertex_set;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (vertex_map[i]->isBoundary) {
            vertex_set = getMeshBoundry(i);
            break;
        }
    }
    if (!vertex_set.size()) {
        std::cerr << "not support closed-PolygonMesh yet" << std::endl;
        return;
    }
    float boundryLen = 0.0f;
    std::vector<float> length;
    int n = vertex_set.size();
    for (int i = 0; i < n; ++i) {
        int cur_pos = i;
        int next_pos = (i + 1) % n;
        HalfEdgeVertex *v0 = vertex_set.at(cur_pos);
        HalfEdgeVertex *v1 = vertex_set.at(next_pos);

        float len = (v1->position - v0->position).norm();
        boundryLen += len;
        length.emplace_back(boundryLen);
    }
    float scale_value = 4.0f / boundryLen;
    int k = length.size();
    for (int i = 0; i < k; ++i) {
        int idx = vertex_set.at(i)->vertex_id;
        if (length[i] * scale_value <= 1.0f) {
            uv_map.position[idx] = {0.0f, length[i] * scale_value, 0.0f};
        } else if (length[i] * scale_value <= 2.0f) {
            uv_map.position[idx] = {length[i] * scale_value - 1.0f, 1.0f, 0.0f};
        } else if (length[i] * scale_value <= 3.0f) {
            uv_map.position[idx] = {1.0f, 3.0f - length[i] * scale_value, 0.0f};
        } else {
            uv_map.position[idx] = {4.0f - length[i] * scale_value, 0.0f, 0.0f};
        }
    }

    globalSmooth(mode);
}

void PolygonMesh::generateUV() {
    // getUVMap(CotangentWeight);
    generateUVMap();
}

void PolygonMesh::LaplaceBeltramiCompute() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(i);
            float voronoi_area = voronoiAreaCompute(edge_set, vertex_map[i]->position);
            // cout<<voronoi_area<<endl;
            int n = edge_set.size();
            vertex_map[i]->curvate = 0.0f;
            Eigen::Vector3f sum(0.0f, 0.0f, 0.0f);
            for (int k = 0; k < n; ++k) {
                Eigen::Vector3f PQ = edge_set.at(k)->vertex->position - vertex_map[i]->position;
                HalfEdgeEdge *neighbor = edge_set.at(k)->pair->next;
                Eigen::Vector3f right_vec = vertex_map[i]->position - edge_set.at(k)->next->vertex->position;
                Eigen::Vector3f left_vec = vertex_map[i]->position - neighbor->vertex->position;
                Eigen::Vector3f left_vec_pair = neighbor->next->vertex->position - neighbor->vertex->position;
                Eigen::Vector3f right_vec_pair =
                    edge_set.at(k)->vertex->position - edge_set.at(k)->next->vertex->position;
                float cos_alpha = left_vec.dot(left_vec_pair);
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_alpha = left_vec.cross(left_vec_pair).norm();
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                sum += PQ * (cos_alpha / sin_alpha + cos_beta / sin_beta);
                // cout<<"alpha="<<tanf(alpha)<<",beta="<<tanf(beta)<<endl;
                vertex_map[i]->curvate += PQ.norm() * (cos_alpha / sin_alpha + cos_beta / sin_beta);
            }
            vertex_map[i]->curvate /= 2.0 * voronoi_area;
            vertex_map[i]->curvate_direction = sum; ///(4.0*voronoi_area);
                                                    // cout<<obj.vertex_map[j]->curvate<<endl;
        }
    }
}

void PolygonMesh::GaussBonnetCompute() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(i);
            float voronoi_area = voronoiAreaCompute(edge_set, vertex_map[i]->position);
            // cout<<voronoi_area<<endl;
            int n = edge_set.size();
            float sum = 0.0f;
            for (int k = 0; k < n; ++k) {
                Eigen::Vector3f left_vec = edge_set.at(k)->vertex->position - vertex_map[i]->position;
                Eigen::Vector3f right_vec = edge_set.at(k)->next->vertex->position - vertex_map[i]->position;
                // Vector3f PQ = edge_set->at(k)->vertex->position -
                // vertex_map[i]->position;
                float theta = std::acosf(left_vec.dot(right_vec) / (left_vec.norm() * right_vec.norm()));
                sum += theta;
            }
            vertex_map[i]->curvate = (2 * M_PI - sum) / voronoi_area;
        }
    }
}

bool circle(Eigen::Vector3f &a, Eigen::Vector3f &b, Eigen::Vector3f &c, Eigen::Vector3f &o) {
    // Check that bc is a "right turn" from ab.
    if ((b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y()) > 0)
        return false;

    // Algorithm from O'Rourke 2ed p. 189.
    float A = b.x() - a.x();
    float B = b.y() - a.y();
    float C = c.x() - a.x();
    float D = c.y() - a.y();
    float E = A * (a.x() + b.x()) + B * (a.y() + b.y());
    float F = C * (a.x() + c.x()) + D * (a.y() + c.y());
    float G = 2 * (A * (c.y() - b.y()) - B * (c.x() - b.x()));

    if (abs(G) < 1e-6)
        return false; // Points are co-linear.

    // Point o is the center of the circle.
    o.x() = (D * E - B * F) / G;
    o.y() = (A * F - C * E) / G;
    o.z() = 0.0f;

    return true;
}

void PolygonMesh::generateVoronoi(std::shared_ptr<PolygonMesh> &voronoi) {
    // std::map<Eigen::Vector3f, int, VectorCmp> vertex_set;
    std::unordered_set<int> vertex_set;
    int idx = 0;
    int face_idx = 0;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(i);
            int m = edge_set.size();
            if (m >= 3) {
                std::vector<int> tmp;
                for (int j = m - 1; j >= 0; --j) {
                    HalfEdgeVertex *v = edge_set.at(j)->vertex;
                    int u_idx = ((j - 1) < 0) ? m - 1 : j - 1;
                    HalfEdgeVertex *u = edge_set.at(u_idx)->vertex;
                    Eigen::Vector3f o;
                    int v_id;
                    if (circle(vertex_map[i]->position, u->position, v->position, o)) {
                        int face_id = edge_set.at(j)->face->face_id;
                        if (vertex_set.find(face_id) == vertex_set.end()) {
                            voronoi->addVertex(face_id, o);
                            vertex_set.insert(face_id);
                        }
                        v_id = face_id;
                        tmp.emplace_back(v_id);
                    }
                }
                if (tmp.size() >= 3)
                    voronoi->addFace(face_idx++, tmp);
            }
        }
    }
    voronoi->meshFinalized();
}

std::unique_ptr<Graph> PolygonMesh::mapToGraph() {
    std::unique_ptr<Graph> graph = std::make_unique<Graph>();
    for (auto it = half_edge_map.begin(); it != half_edge_map.end(); ++it) {
        EdgeNode e(it->first.u, it->first.v);
        graph->addEdge(e);
    }
    return graph;
}

void PolygonMesh::meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map) {
    ComputeVertexNormal();
    int n = vertex_map.size();
    if (n < 3)
        return;
    std::vector<Eigen::Vector3f> new_vertex(n, Eigen::Vector3f(0.0f, 0.0f, 0.0f));
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            std::vector<HalfEdgeEdge *> edge_set = getAdjacentEdge(i);
            int m = edge_set.size();
            Eigen::Vector3f gravity(0.0f, 0.0f, 0.0f);
            float S_sum = 0;
            for (int j = 0; j < m; ++j) {
                Eigen::Vector3f A = vertex_map[i]->position;
                Eigen::Vector3f B = edge_set.at(j)->vertex->position;
                Eigen::Vector3f C = edge_set.at(j)->next->vertex->position;
                Eigen::Vector3f tri_gravity = (A + B + C) / 3.0f;
                Eigen::Vector3f c = B - A;
                Eigen::Vector3f b = A - C;
                float S = b.cross(c).norm() / 2.0;
                gravity += S * tri_gravity;
                S_sum += S;
            }
            new_vertex[i] = gravity / S_sum;
        } else {
            new_vertex[i] = vertex_map[i]->position;
        }
    }
    points_map.clear();
    for (int i = 0; i < n; ++i) {
        if (points_map.find(new_vertex[i]) == points_map.end())
            points_map.insert(std::pair<Eigen::Vector3f, int>(new_vertex[i], points_map.size()));
    }
}

void PolygonMesh::scalePoints(int width, int height) {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        vertex_map[i]->position(0) /= width;
        vertex_map[i]->position(1) /= height;
    }
}

} // namespace Geometry
} // namespace Vernon
