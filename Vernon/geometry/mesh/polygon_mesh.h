#ifndef POLYGON_MESH_H
#define POLYGON_MESH_H

#include "geometry/common.h"
#include "half_edge.h"
#include "utils/bvh.h"
// #include "utils/container.h"
#include "geometry/common/implicit_surface.h"
#include "utils/graph.h"

#include <iostream>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#define LaplaceBeltrami 0
#define GaussBonnet 1
#define UniformWeight 2
#define CotangentWeight 3

#define VERTEX_UPDATE 1
#define NORMAL_UPDATE 2
#define TEX_COORD_UPDATE 4
#define AMBIENT_UPDATE 8

namespace Vernon {
namespace Geometry {

enum SubdivisionType { LOOP_SUBDIVISION, CATNULLCLARK_SUBDIVISION };

class PolygonMesh : public Primitive {
public:
    PolygonMesh();
    PolygonMesh(const std::string &objFilePath);

    PolygonMesh(const PolygonMesh &pm);
    PolygonMesh(PolygonMesh &&pm);
    PolygonMesh &operator=(const PolygonMesh &pm);
    PolygonMesh &operator=(PolygonMesh &&pm);

    void deepCopyWithMesh(const PolygonMesh &mesh);
    void saveToFile(const std::string &filename);
    void reconstructMesh(const std::string &pointsCloudFilePath);
    // subdivision
    void CatmullClarkSubdivision();
    virtual void subdivision(SubdivisionType type, int level);
    void generateUV();
    /// \brief main smooth call
    void smooth(int level, bool is_global);
    // step smooth and global smooth
    void smooth(float lambda, int times);
    void globalSmooth(int mode = CotangentWeight);

    void localSubdivision(std::unordered_set<int> &face_index, std::unordered_map<int, bool> &boundry_vertex);

    void getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices,
                                std::unordered_map<int, bool> &boundry_vertex, int face_id,
                                Eigen::Vector3f &center_point, float radius);
    void getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices, int face_id,
                                Eigen::Vector3f &center_point, float radius);
    /// \brief generte mesh according to defined surface (sucn as z = x + y)
    /// \param define generated mesh region
    /// \param define resolution of mesh, cell width is about width / 2 ^ level
    /// \param surface to be generated
    void generateImplicitSurface(const AxisAlignedBound3f &region, int level,
                                 std::unique_ptr<ImplicitSurface> &surface);
    void generateImplicitSurface(ImplicitSurface *surface, float iso, Grid &grid);
    int allocateFaceID();
    int allocateVertexID();
    // add vertex in mesh
    void addVertex(int idx, const Eigen::Vector3f &vert, const std::string &mesh_group_name = "MeshGroup0");
    /// \brief add vertex into current mesh
    /// \param vert: define vertex position
    /// \param mesh_group_name: define mesh group name
    /// \return automatically generated vertex index
    int addVertex(const Eigen::Vector3f &vert, const std::string &mesh_group_name = "MeshGroup0");
    void addEdge(int u, int v, int face_id = -1);
    int addVertexOnFace(int face_id, const Eigen::Vector3f &ref_pos);
    int addVertexOnEdge(uint64_t e_id, const Eigen::Vector3f &ref_pos);
    // add faces in mesh
    int addFace(int idx, const std::vector<int> &vert_idx, const std::string &mesh_group_name = "MeshGroup0");
    /// \brief add face into current mesh
    /// \param vert_idx: define vertex index in counter-clockwise manner
    /// \param mesh_group_name: define mesh group name
    /// \return automatically generated face index
    int addFace(const std::vector<int> &vert_idx, const std::string &mesh_group_name = "MeshGroup0");
    // delete vertex in mesh
    void deleteVertex(int idx);
    // delete edge in mesh
    void deleteEdge(uint64 idx);
    // delete face in mesh
    void deleteFace(int idx);
    // edge contraction in mesh
    void edgeContraction(int u, int v, Eigen::Vector3f &newPos, std::vector<int> &adjacent_vert);
    void mirrorOnPlane(const PlaneSurface3f &plane);
    void mirrorOnPoint(const Eigen::Vector3f &point);
    // postprocess for mesh
    void meshFinalized();
    void faceTriangulation(int idx);

    void paintColor(const Eigen::Vector3f &rgb);
    void applyMaterial(const std::shared_ptr<Render::Material> &material);
    void applyMaterial(const std::shared_ptr<Render::Material> &material, const std::string &mesh_group_name);
    void resetMaterial();

    void setTexCoord(int vert_id, Eigen::Vector2f &coord) { vertex_map[vert_id]->tex = coord; }
    void setNormal(int vert_id, Eigen::Vector3f &normal) { vertex_map[vert_id]->normal = normal; }
    void setSmoothLevel(int level, const std::string &mesh_group_name) {
        material_group[mesh_group_name].smooth_level = level;
    }
    void setMaterialGroup(const std::string &name, MaterialGroup &group) { material_group[name] = group; }
    void setTransformOrigin(const Eigen::Vector3f &origin) {
        // frame().origin() = origin;
        // frame().localOrigin() = origin;
        _frame.origin() = origin;
        _frame.localOrigin() = origin;
    }
    // calculate intersection between mesh and ray
    void rayIntersection(const Ray3f &ray, RayIntersectionf &intersection) const override;
    void regionSelection(Frustum3f &region, ShapeRelationResult &relation,
                         std::function<bool(ShapeRelation)> filter) const override;
    // return the clockwise boundry of mesh
    std::vector<HalfEdgeVertex *> getMeshBoundry(int index);

    Boundry getLongestBoundry();

    void getUVMap(int mode = CotangentWeight);
    // PolygonMesh *getUVMapping() { return uv_mapping.get(); }
    UVInfo &getUVInfo() { return uv_map; }

    void generateVoronoi(std::shared_ptr<PolygonMesh> &voronoi);
    // calculate per vertex curvate
    void MeanCurvature(int mode);
    // calculate per vertex normal
    void ComputeVertexNormal();

    // mesh automatic improvement
    void meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map);
    void scalePoints(int width, int height);

    void getNeighbourEdges(std::vector<UndirectedEdge> &edge_pair);

    void buildHierachyBoundBox();
    void updateVertex(std::unordered_map<int, HalfEdgeVertex *> &vertex) {
        vertex_map = vertex;
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateVertex(std::unordered_map<int, Eigen::Vector3f> &vertex) {
        _center.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position = vertex[it->first];
            _center += it->second->position;
        }
        _center /= vertex_map.size();
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateVertexTexCoord(std::unordered_map<int, HalfEdgeVertex *> &vertex) {
        vertex_map = vertex;
        updateRenderBuffer(TEX_COORD_UPDATE);
    }
    void moveCentroid(const Eigen::Vector3f &c) {
        Eigen::Vector3f dist = c - _center;
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position += dist;
        }
        _center = c;
        // ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void scaleFromCentroid(const Eigen::Vector3f &s) {
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            Eigen::Vector3f dist = it->second->position - _center;
            dist.x() *= s.x();
            dist.y() *= s.y();
            dist.z() *= s.z();
            it->second->position = _center + dist;
        }
        meshUpdate();
    }
    void meshUpdate();
    void updateRenderBuffer(int update_mode);
    size_t maxVertexIndex() { return max_vert_idx; }
    // fetch mesh primitives
    std::unordered_map<int, HalfEdgeVertex *> &getVertices();
    std::unordered_map<DirectedEdge, HalfEdgeEdge *, DirectedEdge::Hash> &getHalfEdges();
    std::unordered_map<uint64_t, MeshEdge *> &getUndirectedEdges();
    std::unordered_map<int, HalfEdgeFace *> &getFaces();
    void getVertices(std::unordered_map<int, Eigen::Vector3f> &vertices);
    std::vector<std::vector<int>> &getFaceIndex() { return faces_index; }
    std::vector<int> &getFaceVertices(int i) { return faces_index[i]; }
    std::unordered_map<std::string, MaterialGroup> &getMaterialGroup() { return material_group; }
    /// \brief get the vertex index surrounding with edge <u, v>
    /// \param one endpoint of edge
    /// \param another endpoint of edge
    std::vector<int> getAdjacentVertexOfEdge(int u, int v);
    /// \brief get all boundries in mesh
    const std::vector<Boundry> &getBoundries() const { return boundries; }

    const Eigen::Vector3f &center() const { return _center; }
    // 0 is opaque, 0~1 is transparency
    bool isTransparent() { return _transparency > 1e-6; }
    float &transparency() { return _transparency; }
    // new version with smart pointer
    std::vector<HalfEdgeEdge *> getAdjacentEdge(int index);
    std::vector<HalfEdgeFace *> getAdjacentFace(int index);

    // runtime modify vertex data
    void setVertexTextureCoord(int idx, Eigen::Vector2f &tex) { vertex_map[idx]->tex = tex; }
    void setVertexNormal(int idx, Eigen::Vector3f &normal) { vertex_map[idx]->normal = normal; }
    void setVertexWeight(int idx, std::vector<float> &weights) { vertex_map[idx]->skin.weights = weights; }
    void setVertexJoint(int idx, std::vector<Joint *> &joints) { vertex_map[idx]->skin.joints = joints; }
    std::unique_ptr<Graph> mapToGraph();
    std::vector<int> findBoundryFromEndToEnd(int start, int end);
    // release mesh occupied memory
    void reset();

    ~PolygonMesh();

protected:
    // transform model
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const Utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const Utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const Utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const Utils::Frame3f &ref_frame) override;
    /// \brief find all boundries in mesh and write to boundries
    void findBoundries();

    void LaplaceBeltramiCompute();
    void GaussBonnetCompute();

    Eigen::Vector3f _center;
    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;

    std::unordered_map<DirectedEdge, HalfEdgeEdge *, DirectedEdge::Hash> half_edge_map;
    std::unordered_map<uint64_t, MeshEdge *> undirected_edge_map;
    // mesh may have several boundries
    std::vector<Boundry> boundries;
    // store each faces' vertex id
    std::vector<std::vector<int>> faces_index;
    std::unordered_map<std::string, MaterialGroup> material_group;

    UVInfo uv_map;

    Utils::BVHTree bvh;

    float _transparency;
    int max_vert_idx = 0;
    int max_face_idx = 0;
};

} // namespace Geometry
} // namespace Vernon

#endif // POLYGON_MESH_H
