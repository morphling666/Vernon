#ifndef POLYGON_MESH_H
#define POLYGON_MESH_H

#include "HalfEdge.h"
#include "geometry/object.h"
#include "mesh.h"
#include "mesh_loader.h"
#include "render/Shader.h"
#include "render/gbuffer.h"
#include "utils/bvh_new.h"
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

#define VERTEX_UPDATE 1
#define NORMAL_UPDATE 2
#define TEX_COORD_UPDATE 4
#define AMBIENT_UPDATE 8

namespace Vernon {
namespace Geometry {

struct MeshFaceIntersection : public ObjectIntersection {
    MeshFaceIntersection() : ObjectIntersection() { type = Utils::MESHFACE_INTERSECTION; }
    MeshFaceIntersection(bool hit_, float step) : ObjectIntersection(hit_, step) {
        type = Utils::MESHFACE_INTERSECTION;
    }
    int face_id;
};

struct MeshEdgeIntersection : public ObjectIntersection {
    MeshEdgeIntersection() : ObjectIntersection() { type = Utils::MESHEDGE_INTERSECTION; }
    MeshEdgeIntersection(bool hit_, float step) : ObjectIntersection(hit_, step) {
        type = Utils::MESHEDGE_INTERSECTION;
    }
    uint64_t edge_id;
};

struct MeshVertexIntersection : public ObjectIntersection {
    MeshVertexIntersection() : ObjectIntersection() { type = Utils::MESHVERTEX_INTERSECTION; }
    MeshVertexIntersection(bool hit_, float step) : ObjectIntersection(hit_, step) {
        type = Utils::MESHVERTEX_INTERSECTION;
    }
    int vertex_id;
};

struct SurfaceFaceRelation : public SurfaceObjectRelation {
    SurfaceFaceRelation() : SurfaceObjectRelation() { type = MESHFACE_RELATION; }
    std::vector<int> face_id;
};

struct SurfaceEdgeRelation : public SurfaceObjectRelation {
    SurfaceEdgeRelation() : SurfaceObjectRelation() { type = MESHEDGE_RELATION; }
    std::vector<uint64_t> edge_id;
};

struct SurfaceVertexRelation : public SurfaceObjectRelation {
    SurfaceVertexRelation() : SurfaceObjectRelation() { type = MESHVERTEX_RELATION; }
    std::vector<int> vertex_id;
};

class PolygonMesh : public Object {
public:
    PolygonMesh(Utils::TransformTreeSystem<Primitive> *sys = nullptr);
    PolygonMesh(const std::string &objFilePath, Utils::TransformTreeSystem<Primitive> *sys = nullptr);

    PolygonMesh(const PolygonMesh &pm);
    PolygonMesh &operator=(const PolygonMesh &pm);

    void deepCopyWithMesh(const PolygonMesh &mesh);
    void saveToFile(const std::string &filename);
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
                                std::unordered_map<int, bool> &boundry_vertex, int face_id,
                                Eigen::Vector3f &center_point, float radius);
    void getNeighbourFaceRegion(std::unordered_set<int> &faces, std::unordered_set<int> &vertices, int face_id,
                                Eigen::Vector3f &center_point, float radius);
    /// \brief generte mesh according to defined surface (sucn as z = x + y)
    /// \param define generated mesh region
    /// \param define resolution of mesh, cell width is about width / 2 ^ level
    /// \param surface to be generated
    void generateImplicitSurface(const Utils::BoundBox3f &region, int level, std::unique_ptr<ImplicitSurface> &surface);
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
    void mirrorOnPlane(const PlaneSurface &plane);
    void mirrorOnPoint(const Eigen::Vector3f &point);
    // postprocess for mesh
    void meshFinalized();
    void faceTriangulation(int idx);

    void applyMaterial(const std::shared_ptr<Render::Material> &material);
    void applyMaterial(const std::shared_ptr<Render::Material> &material, const std::string &mesh_group_name);
    void resetMaterial();
    void applyPhysicalTrait(const std::shared_ptr<PhysicsEngine::PhysicalElement> &pe);
    void resetPhysicalTrait();

    void setShadowMap(Eigen::Matrix4f &MVP, GLuint tex) {
        lightMVP = MVP;
        shadowMapTexture = tex;
    }
    void setGBuffer(Render::GBuffer &buffer) { gBuffer = buffer; }
    void setTexCoord(int vert_id, Eigen::Vector2f &coord) { vertex_map[vert_id]->tex = coord; }
    void setNormal(int vert_id, Eigen::Vector3f &normal) { vertex_map[vert_id]->normal = normal; }
    void setSmoothLevel(int level, const std::string &mesh_group_name) {
        material_group[mesh_group_name].smooth_level = level;
    }
    void setMaterialGroup(const std::string &name, MaterialGroup &group) { material_group[name] = group; }
    void setTransformOrigin(const Eigen::Vector3f &origin) {
        transform.origin = origin;
        transform.local_origin = origin;
    }
    // return the clockwise boundry of mesh
    std::unique_ptr<std::vector<HalfEdgeVertex *>> getMeshBoundry(int index);
    // rendering primitives prepare
    void prepareForRender();
    void prepareForFlattenRender();
    // render objects
    void renderVertex() override;
    void renderEdge() override;
    void renderFace() override;
    void renderNormal() override;
    void renderGeodesic() override;
    void renderSilhouette() override;
    void renderFlattenFace();
    void hightlightVertices(std::unordered_set<int> &v_id, const Eigen::Vector3f &color);
    void hightlightEdges(std::unordered_set<uint64_t> &e_id, const Eigen::Vector3f &color);
    void hightlightFaces(std::unordered_set<int> &f_id, const Eigen::Vector3f &color);
    // transform model
    void translate(const Eigen::Vector3f &offset) override;
    void scale(const Eigen::Vector3f &sc) override;
    void rotate(float angle, const Eigen::Vector3f &axis) override;
    void rotate(const Eigen::Matrix3f &rotation) override;
    void trsTransform(const Eigen::Matrix4f &trans) override;
    void generalTransform(const Eigen::Matrix4f &trans) override;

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

    void buildHierachyBoundBox();
    void updateVertex(std::unordered_map<int, HalfEdgeVertex *> &vertex) {
        vertex_map = vertex;
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateVertex(std::unordered_map<int, Eigen::Vector3f> &vertex) {
        centroid.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position = vertex[it->first];
            centroid += it->second->position;
        }
        centroid /= vertex_map.size();
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateVertexTexCoord(std::unordered_map<int, HalfEdgeVertex *> &vertex) {
        vertex_map = vertex;
        updateRenderBuffer(TEX_COORD_UPDATE);
    }
    void moveCentroid(const Eigen::Vector3f &c) {
        Eigen::Vector3f dist = c - centroid;
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position += dist;
        }
        centroid = c;
        // ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void sizeScale(const Eigen::Vector3f &s) {
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            Eigen::Vector3f dist = it->second->position - centroid;
            dist.x() *= s.x();
            dist.y() *= s.y();
            dist.z() *= s.z();
            it->second->position = centroid + dist;
        }
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void meshUpdate() {
        centroid.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            centroid += it->second->position;
        }
        centroid /= vertex_map.size();
        ComputeVertexNormal();
        updateRenderBuffer(VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
        buildHierachyBoundBox();
    }
    void updateRenderBuffer(int update_mode);
    size_t maxVertexIndex() { return max_vert_idx; }
    // fetch mesh primitives
    std::unordered_map<int, HalfEdgeVertex *> &getVertices();
    std::map<std::pair<int, int>, HalfEdgeEdge *> &getEdges();
    std::unordered_map<uint64_t, MeshEdge *> &getUniqueEdges();
    std::unordered_map<int, HalfEdgeFace *> &getFaces();
    void getVertices(std::unordered_map<int, Eigen::Vector3f> &vertices);
    std::vector<std::vector<int>> &getFaceIndex() { return faces_index; }
    std::vector<int> &getFaceVertices(int i) { return faces_index[i]; }
    std::unordered_map<std::string, MaterialGroup> &getMaterialGroup() { return material_group; }
    std::unordered_map<std::string, std::vector<int>> &getTriangleIndexBuffer() { return triangle_index_buffer; }
    // new version with smart pointer
    std::unique_ptr<std::vector<HalfEdgeEdge *>> getAdjacentEdge(int index);
    std::unique_ptr<std::vector<HalfEdgeFace *>> getAdjacentFace(int index);

    // runtime modify vertex data
    void setVertexTextureCoord(int idx, Eigen::Vector2f &tex) { vertex_map[idx]->tex = tex; }
    void setVertexNormal(int idx, Eigen::Vector3f &normal) { vertex_map[idx]->normal = normal; }
    void setVertexWeight(int idx, std::vector<float> &weights) { vertex_map[idx]->skin.weights = weights; }
    void setVertexJoint(int idx, std::vector<Joint *> &joints) { vertex_map[idx]->skin.joints = joints; }
    std::unique_ptr<Graph> mapToGraph();
    std::unique_ptr<std::vector<int>> findBoundryFromEndToEnd(int start, int end);
    // transform on mesh
    // void setTransform(glm::mat4 &transform) { model = transform * model; }
    // release mesh occupied memory
    void reset();

    ~PolygonMesh();

    // std::shared_ptr<PhysicalElement> physical_elem;

protected:
    /// \brief find all boundries in mesh and write to boundries
    void findBoundries();
    /// \brief find silhouette in mesh and write to silhouette buffer
    void findSilhouette();
    // initialize shaders for rendering
    void initShader();
    // obj format loader
    // VernonResult loadObjectFile(const std::string &objFilePath);
    // mtl format parser
    // void materialParser(std::string &mtl_dir, std::string &mtl_filename);
    // step smooth and global smooth
    void smooth(float lambda, int times);
    void globalSmooth(int mode = CotangentWeight);

    // calculate intersection between mesh and ray
    void rayIntersection(const Utils::Ray3f &ray, Utils::Intersection &intersection) override;
    void regionSelection(ViewField &region, SurfaceRelation &relation,
                         std::function<bool(SurfaceRelationType)> filter) override;
    /// \brief update Hessian and gradient
    void updateGradientAndHessian(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, float &total_energy, int size,
                                  bool Hessain_mask = false);
    void firstOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                          float total_energy, int size);
    void secondOrderSolver(Eigen::MatrixXf &Hessian, Eigen::VectorXf &gradient, Eigen::VectorXf &uv_coord,
                           float total_energy, int size);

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
    std::unordered_map<uint64_t, MeshEdge *> unique_edge_map;
    // mesh may have several boundries
    std::vector<Boundry> boundries;
    // silhouette edges index
    std::vector<int> silhouette;

    UVInfo uv_map;
    PolygonMesh *uv_mapping = NULL;

    std::unordered_map<int, Eigen::Matrix4f> error_map;
    std::unordered_set<EdgePair, EdgePairHash> edge_pair;
    std::map<EdgePair, std::vector<int>> quadric_error;
    // accelarate render, so we prepare vertex information and face index when
    // mesh finalize
    std::vector<float> render_buffer;
    std::vector<float> flatten_render_buffer;

    std::unordered_map<std::string, std::vector<int>> triangle_index_buffer;
    std::unordered_map<std::string, std::vector<int>> triangle_index_flatten_buffer;
    // store each faces' vertex id
    std::vector<std::vector<int>> faces_index;

    std::unordered_map<int, HeatFlowBasedMethod> heat;
    bool globalIllumination = false;
    // Eigen::Vector3f centriod;
    // std::unordered_map<std::string, MeshGroup> mesh_group;
    std::unordered_map<std::string, MaterialGroup> material_group;
    std::unordered_map<std::string, PhysicalGroup> physical_group;
    // std::vector<std::shared_ptr<MeshGroup>> hierarchy_mesh;
    Utils::BVHTree bvh;
    Eigen::Matrix4f lightMVP;
    GLuint shadowMapTexture;
    Render::GBuffer gBuffer;

    Render::Shader vertexShader;
    Render::Shader edgeShader;
    Render::Shader GlobalIllumionShader; // ssr

    Render::Shader vertex_hightlight_shader;
    Render::Shader edge_hightlight_shader;
    Render::Shader face_hightlight_shader;

    GLuint VAO, VBO;

    int max_vert_idx = 0;
    int max_face_idx = 0;

    std::unordered_set<int> vertex_index_usage;
    std::unordered_set<int> face_index_usage;
};

} // namespace Geometry
} // namespace Vernon

#endif // POLYGON_MESH_H
