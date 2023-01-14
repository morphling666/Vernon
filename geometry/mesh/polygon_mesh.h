#ifndef POLYGON_MESH_H
#define POLYGON_MESH_H

#include "HalfEdge.h"
#include "render/Shader.h"
#include "gbuffer.h"
#include "mesh.h"
#include "geometry/object.h"
#include "utils/BVH.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"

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

// operation type
#define DeleteVertex 0
#define AddVertex 1
#define DeleteEdge 2
#define AddEdge 3
#define DeleteFace 4
#define AddFace 5
#define EdgeContraction 6
#define LevelSmooth 7
#define GlobalSmooth 8
#define Tessellation 9

#define VERTEX_UPDATE 1
#define NORMAL_UPDATE 2
#define TEX_COORD_UPDATE 4
#define AMBIENT_UPDATE 8

namespace Vernon {


class PolygonMesh: public Object
{
public:
    PolygonMesh();
    PolygonMesh(const PolygonMesh &pm);
    PolygonMesh &operator=(const PolygonMesh &pm);
    PolygonMesh(const std::string &objFilePath);
    VernonResult loadMesh(const std::string &objFilePath) {
        return loadObjectFile(objFilePath);
    }
    void deepCopyWithMesh(const PolygonMesh &mesh);
    void reconstructMesh(const std::string &pointsCloudFilePath);
    // subdivision
    void CatmullClarkSubdivision();
    void subdivision(SubdivisionType type, int level) override;
    void generateUV() override;
    void smooth(int level, bool is_global) override;
    void localSubdivision(std::unordered_set<int> &face_index, std::unordered_map<int, bool> &boundry_vertex);
    void generateLOD(int level) override;
    // geodesic distance
    // refer to siggraph13 paper: A New Approach to Computing Distance Based on
    // estimate geodesic distance with Heat Flow method
    void geodesicDistanceWithHeatFlow(int vertex_id);
    void getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices,
                                std::unordered_map<int, bool> &boundry_vertex,
                                int face_id, Eigen::Vector3f &center_point, float radius);
    void getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices,
                                int face_id, Eigen::Vector3f &center_point, float radius);
    /// \brief generte mesh according to defined surface (sucn as z = x + y)
    /// \param define generated mesh region
    /// \param define resolution of mesh, cell width is about width / 2 ^ level
    /// \param surface to be generated
    void generateImplicitSurface(const BoundBox &region, int level,
                                 std::unique_ptr<ImplicitSurface> &surface);
    void generateImplicitSurface(ImplicitSurface *surface, float iso,
                                 Grid &grid);
    int allocateFaceID();
    int allocateVertexID();
    // add vertex in mesh
    void addVertex(int idx, const Eigen::Vector3f &vert, const std::string &mesh_group_name = "MeshGroup0");
    /// \brief add vertex into current mesh
    /// \param vert: define vertex position
    /// \param mesh_group_name: define mesh group name
    /// \return automatically generated vertex index
    int addVertex(const Eigen::Vector3f &vert, const std::string &mesh_group_name = "MeshGroup0");
    // add faces in mesh
    VernonResult addFace(int idx, const std::vector<int> &vert_idx,
                         const std::string &mesh_group_name = "MeshGroup0");
    /// \brief add face into current mesh
    /// \param vert_idx: define vertex index in counter-clockwise manner
    /// \param mesh_group_name: define mesh group name
    /// \return automatically generated face index
    int addFace(const std::vector<int> &vert_idx, const std::string &mesh_group_name = "MeshGroup0");
    // delete vertex in mesh
    void deleteVertex(int idx);
    //delete face in mesh
    void deleteFace(int idx);
    // edge contraction in mesh
    void edgeContraction(int u, int v, Eigen::Vector3f &newPos,
                         std::vector<int> &adjacent_vert);
    // postprocess for mesh
    void meshFinalized();

    void applyMaterial(const std::shared_ptr<Material> &material) override;
    void applyMaterial(const std::shared_ptr<Material> &material, const std::string &mesh_group_name);
    void resetMaterial() override;
    void applyPhysicalTrait(const std::shared_ptr<PhysicalElement> &pe) override;
    void resetPhysicalTrait() override;

    // std::vector<HalfEdgeVertex *> *getMeshBoundry(int index);
    // return the clockwise boundry of mesh
    std::unique_ptr<std::vector<HalfEdgeVertex *>> getMeshBoundry(int index);
    // calculate intersection between mesh and ray
    Intersection rayIntersect(Ray &ray) override;
    MeshIntersection rayIntersectWithMesh(Ray &ray);

    // rendering primitives prepare
    void prepareForRender();
    // render objects
    void renderVertex() override;
    void renderEdge() override;
    void renderFace() override;
    void renderNormal() override;
    void renderCoordinates() override;
    void renderGeodesic() override;
    void renderSilhouette() override;
    // transform model
    void objectTranslate(const Eigen::Vector3f &offset) override;
    void objectScale(const Eigen::Vector3f &sc) override;
    void objectRotate(float angle, const Eigen::Vector3f &axis) override;
    void objectTransform(const glm::mat4 &trans) override;

    void enableGlobalIllumination() { globalIllumination = true; }
    void disableGlobalIllumination() { globalIllumination = false; }
    // render pass related data
    void renderShadowMap();
    void renderGBuffers();

    Boundry getLongestBoundry();
    void generateUVMap();

    void getUVMap(int mode = CotangentWeight);
    PolygonMesh *getUVMapping() { return uv_mapping; }
    void generateVoronoi(std::shared_ptr<PolygonMesh> &voronoi);
    // calculate per vertex curvate
    void MeanCurvature(int mode);
    // calculate per vertex normal
    void ComputeVertexNormal();

    // mesh automatic improvement
    void meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map);
    void scalePoints(int width, int height);

    void getNeighbourEdges(std::vector<EdgePair> &edge_pair);

    void buildHierachyMeshGroup(std::shared_ptr<MeshGroup> &parent_mesh, int level);
    void buildHierachyBoundBox();
    void updateVertex(std::unordered_map<int, HalfEdgeVertex *> &vertex) {
        vertex_map = vertex;
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateVertex(std::unordered_map<int, Eigen::Vector3f> &vertex) {
        coord.origin.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position = vertex[it->first];
            coord.origin += it->second->position;
        }
        coord.origin /= vertex_map.size();
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateVertexTexCoord(std::unordered_map<int, HalfEdgeVertex *> &vertex) {
        vertex_map = vertex;
        updateRenderBuffer(TEX_COORD_UPDATE);
    }
    void moveCentroid(const Eigen::Vector3f &c) {
        Eigen::Vector3f dist = c - coord.origin;
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position += dist;
        }
        coord.origin = c;
        // ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void sizeScale(const Eigen::Vector3f &s) {
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            Eigen::Vector3f dist = it->second->position - coord.origin;
            dist.x() *= s.x();
            dist.y() *= s.y();
            dist.z() *= s.z();
            it->second->position = coord.origin + dist;
        }
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void meshUpdate() {
        coord.origin.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            coord.origin += it->second->position;
        }
        coord.origin /= vertex_map.size();
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateRenderBuffer(int update_mode);
    // fetch mesh primitives
    std::unordered_map<int, HalfEdgeVertex *> &getVertices();
    std::map<std::pair<int, int>, HalfEdgeEdge *> &getEdges();
    std::unordered_map<int, HalfEdgeFace *> &getFaces();
    void getVertices(std::unordered_map<int, Eigen::Vector3f> &vertices);
    std::vector<std::vector<int>> &getFaceIndex() { return faces_index; }
    std::vector<int> &getFaceVertices(int i) { return faces_index[i]; }
    std::unordered_map<std::string, MeshGroup> &getMeshGroup() { return mesh_group; }
    // new version with smart pointer
    std::unique_ptr<std::vector<HalfEdgeEdge *>> getAdjacentEdge(int index);
    std::unique_ptr<std::vector<HalfEdgeFace *>> getAdjacentFace(int index);

    Eigen::Vector3f &getCentriod() { return coord.origin; }
    BoundBox &getBoundBox() override { return topBoundBox; }
    // runtime modify vertex data
    void setVertexTextureCoord(int idx, Eigen::Vector2f &tex) {
        vertex_map[idx]->tex = tex;
    }
    void setVertexNormal(int idx, Eigen::Vector3f &normal) {
        vertex_map[idx]->normal = normal;
    }
    void setVertexWeight(int idx, std::vector<float> &weights) {
        vertex_map[idx]->skin.weights = weights;
    }
    void setVertexJoint(int idx, std::vector<Joint *> &joints) {
        vertex_map[idx]->skin.joints = joints;
    }
    std::unique_ptr<Graph> mapToGraph();
    std::unique_ptr<std::vector<int>> findBoundryFromEndToEnd(int start, int end);
    // transform on mesh
    void setTransform(glm::mat4 &transform) { model = transform * model; }
    // release mesh occupied memory
    void reset();
    void setExternalTexture(TextureEntry &tex) { extern_tex = tex; }
    ~PolygonMesh();

    std::shared_ptr<PhysicalElement> physical_elem;
protected:
    /// \brief find all boundries in mesh and write to boundries
    void findBoundries();
    /// \brief find silhouette in mesh and write to silhouette buffer
    void findSilhouette();
    // initialize shaders for rendering
    void initShader();
    // obj format loader
    VernonResult loadObjectFile(const std::string &objFilePath);
    // mtl format parser
    void materialParser(std::string &mtl_dir, std::string &mtl_filename);
    // step smooth and global smooth
    void smooth(float lambda, int times);
    void globalSmooth(int mode = CotangentWeight);

    /// \brief update Hessian and gradient
    void updateGradientAndHessian(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, float &total_energy, int size, bool Hessain_mask = false);
    void firstOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord, float total_energy, int size);
    void secondOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord, float total_energy, int size);

    void LaplaceBeltramiCompute();
    void GaussBonnetCompute();
    void updateQuadricError(int idx);
    void deleteQuadricError(int idx, std::unique_ptr<std::vector<HalfEdgeEdge *>> edge_set);
    /// \brief get the vertex index surrounding with edge <u, v>
    /// \param one endpoint of edge
    /// \param another endpoint of edge
    std::unique_ptr<std::vector<int>> getAdjacentVertexOfEdge(int u, int v);
    void updateEdgePair(EdgePair &ep);
    void updateErrorMap(int idx, std::unique_ptr<std::vector<HalfEdgeEdge *>> edge_set);
    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::map<std::pair<int, int>, HalfEdgeEdge *> edge_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;
    // mesh may have several boundries
    std::vector<Boundry> boundries;
    // silhouette edges index
    std::vector<int> silhouette;

    UVInfo uv_map;
    PolygonMesh *uv_mapping = NULL;

    std::unordered_map<int, Eigen::Matrix4f> error_map;
    std::unordered_set<EdgePair, EdgePairHash> edge_pair;
    std::map<EdgePair, std::vector<int>> quadric_error;
    // std::vector<Operation> operation_log;
    // accelarate render, so we prepare vertex information and face index when
    // mesh finalize
    std::vector<float> render_buffer;
    std::vector<float> uniform_buffer;
    std::unordered_map<std::string,
                       std::unordered_map<std::shared_ptr<Material>, std::vector<int>>>
        triangle_index_buffer;
    // store each faces' vertex id
    std::vector<std::vector<int>> faces_index;
    // store vertex position after transforming
    std::vector<Eigen::Vector3f> true_vertex_position;

    std::unordered_map<int, HeatFlowBasedMethod> heat;
    bool globalIllumination = false;
    //Eigen::Vector3f centriod;
    std::unordered_map<std::string, MeshGroup> mesh_group;
    std::vector<std::shared_ptr<MeshGroup>> hierarchy_mesh;
    BVHTree<MeshGroup> bvh;
    Shader coordShader;
    Shader vertexShader;
    Shader edgeShader;
    Shader faceShader;
    Shader GlobalIllumionShader; // ssr
    bool isActive = false;
    bool isSelectMode = false;
    GLuint VAO, VBO;
    GLuint uniformBlock;
    Octree BoundBoxHierarchy;
    int max_vert_idx = 0;
    int max_face_idx = 0;

    std::unordered_set<int> vertex_index_usage;
    std::unordered_set<int> face_index_usage;

    TextureEntry extern_tex;
};

}

#endif // POLYGON_MESH_H
