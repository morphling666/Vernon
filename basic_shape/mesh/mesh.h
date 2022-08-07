#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include "Shader.h"
#include "gbuffer.h"
#include "material/material.h"
#include "utils/BVH.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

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

#define FACES_MODE 1
#define EDGES_MODE 2
#define VERTEX_MODE 4

#define VERTEX_UPDATE 1
#define NORMAL_UPDATE 2
#define TEX_COORD_UPDATE 4
#define AMBIENT_UPDATE 8

class Scene;

struct UVInfo {
    UVInfo() {}
    UVInfo(const UVInfo &uv) {
        position = uv.position;
        texture = uv.texture;
    }
    UVInfo &operator=(const UVInfo &uv) {
        position = uv.position;
        texture = uv.texture;
        return *this;
    }
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::VectorXf> texture;
};

struct EdgePair {
    EdgePair(int vert_u, int vert_v) : u(vert_u), v(vert_v) {}
    EdgePair(const EdgePair &ep) {
        u = ep.u;
        v = ep.v;
        newPos = ep.newPos;
        error = ep.error;
        valid = ep.valid;
        length = ep.length;
    }
    EdgePair &operator=(const EdgePair &ep) {
        u = ep.u;
        v = ep.v;
        newPos = ep.newPos;
        error = ep.error;
        valid = ep.valid;
        length = ep.length;
        return *this;
    }
    bool operator==(const EdgePair &ep) const {
        return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u);
    }
    bool operator<(const EdgePair &ep) const {
        //        if(abs(error - ep.error) < 1e-6){
        //            if(u == ep.u)
        //                return v < ep.v;
        //            else
        //                return u < ep.u;
        //        }
        //        else
        return error < ep.error;
    }
    int u;
    int v;
    float length;
    Eigen::Vector3f newPos;
    float error;
    bool valid;
};

struct edgePairHash {
    size_t operator()(const EdgePair &ep) const { return ep.u ^ ep.v; }
};

struct Grid {
    Eigen::Vector3f v[8];
};

struct coordinate {
    Eigen::Vector3f x = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
    Eigen::Vector3f y = Eigen::Vector3f(0.0f, 1.0f, 0.0f);
    Eigen::Vector3f z = Eigen::Vector3f(0.0f, 0.0f, 1.0f);
};

struct VectorCmp {
    bool operator()(const Eigen::Vector3f &v1,
                    const Eigen::Vector3f &v2) const {
        return (v1.y() > v2.y()) ||
               (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
    }
};

struct EdgePairHash {
    size_t operator()(const EdgePair &ep) const {
        return std::hash<int>()(ep.u) ^ std::hash<int>()(ep.v);
    }
};

struct Vector3iHash {
    size_t operator()(const Eigen::Vector3i &index) const {
        return std::hash<int>()(index(0)) ^ std::hash<int>()(index(1)) ^
               std::hash<int>()(index(2));
    }
};

struct MaterialDescriptor {
    MaterialDescriptor() {}
    MaterialDescriptor(const MaterialDescriptor &md) {
        face_range = md.face_range;
        material_name = md.material_name;
    }
    MaterialDescriptor &operator=(const MaterialDescriptor &md) {
        face_range = md.face_range;
        material_name = md.material_name;
        return *this;
    }
    std::string material_name;
    std::pair<int, int> face_range;
};

struct SmoothDescriptor {
    SmoothDescriptor() {}
    SmoothDescriptor(const SmoothDescriptor &sd) {
        smooth = sd.smooth;
        face_range = sd.face_range;
    }
    SmoothDescriptor &operator=(const SmoothDescriptor &sd) {
        face_range = sd.face_range;
        smooth = sd.smooth;
        return *this;
    }
    int smooth = 0;
    std::pair<int, int> face_range;
};

struct Component {
    Component() {}
    Component(const Component &c) {
        vertex_range = c.vertex_range;
        material_desc = c.material_desc;
        smooth_desc = c.smooth_desc;
    }
    Component &operator=(const Component &c) {
        vertex_range = c.vertex_range;
        material_desc = c.material_desc;
        smooth_desc = c.smooth_desc;
        return *this;
    }
    void reset() {
        material_desc.clear();
        smooth_desc.clear();
        vertex_range = {0, 0};
    }
    std::pair<int, int> vertex_range;
    std::vector<MaterialDescriptor> material_desc;
    std::vector<SmoothDescriptor> smooth_desc;
};

struct MeshGroup {
    std::vector<int> face_index;
    std::vector<int> vector_index;
    Material material;
    int subdivision_level = 0;
    int smooth_level = 0;
};

struct HeatFlowBasedMethod {
    float time_step;
    float heat_miu;
    float distance;
};

enum MeshResult { MeshSuccess, MeshFail };
enum SubdivisionType { LOOP_SUBDIVISION, CATNULLCLARK_SUBDIVISION };

class Mesh {
public:
    Mesh() {
        Eigen::Vector3f ka(0.005, 0.005, 0.005);
        Eigen::Vector3f kd(0.5, 0.5, 0.5);
        Eigen::Vector3f ks(0.7937, 0.7937, 0.7937);
        centriod.setZero();
        material = new Material(ka, kd, ks);
        translation = glm::mat4(1.0);
        scale = glm::mat4(1.0);
        rotation = glm::mat4(1.0);
        model = glm::mat4(1.0);
        initShader();
    }
    Mesh(const std::string &objFilePath) {
        Eigen::Vector3f ka(0.005, 0.005, 0.005);
        Eigen::Vector3f kd(0.5, 0.5, 0.5);
        Eigen::Vector3f ks(0.7937, 0.7937, 0.7937);
        material = new Material(ka, kd, ks);
        centriod.setZero();
        translation = glm::mat4(1.0);
        scale = glm::mat4(1.0);
        rotation = glm::mat4(1.0);
        model = glm::mat4(1.0);
        loadObjectFile(objFilePath);
        initShader();
    }
    void addMesh(const std::string &objFilePath) {
        loadObjectFile(objFilePath);
    }
    void deepCopyWithMesh(const Mesh &mesh);
    void reconstruct_mesh(const std::string &pointsCloudFilePath);
    void generateShpere();
    // subdivision
    void CatmullClarkSubdivision();
    void LoopSubdivision();
    void Subdivision(SubdivisionType type, int level);
    // geodesic distance
    // refer to siggraph13 paper: A New Approach to Computing Distance Based on
    // Heat Flow
    void geodesicDistanceWithHeatFlow(int vertex_id);

    void generateImplicitSurface(ImplicitSurface *surface);
    void generateImplicitSurface(ImplicitSurface *surface, float iso,
                                 Grid &grid);
    void addVertex(int idx, Eigen::Vector3f &vert);
    void deleteVertex(int idx);
    void edgeContraction(int u, int v, Eigen::Vector3f &newPos,
                         std::vector<int> &adjacent_vert);
    MeshResult addFace(int idx, std::vector<int> &vert_idx);
    void addScene(Scene *scene) { viewers = scene; }
    void deleteFace(int idx);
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
    void setTransform(glm::mat4 &transform) { model = transform * model; }
    void MeanCurvature(int mode);
    void applyMaterial(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse,
                       Eigen::Vector3f &specular, PhysicalTraits trait,
                       BoundBoxType box_type, Object *obj);
    void resetMaterial();
    void initShader();
    std::vector<HalfEdgeVertex *> *getMeshBoundry(int index);
    Intersection rayIntersect(Ray &ray);
    void genLOD(int level);
    void smooth(float lambda, int times);
    void globalSmooth(int mode = CotangentWeight);
    void smooth(int level, bool is_global);
    void prepareForRender();
    void render_vertex();
    void render_edge();
    void render_normal();
    void render_face();
    void render_coordinate();
    void render(int renderMode);
    void getShadowMap();
    void getGBuffers();
    void setShadowMap(glm::mat4x4 &MVP, GLuint tex) {
        lightMVP = MVP;
        depthTexture = tex;
    }
    void setGBuffer(GBuffer &buffer) { gBuffer = buffer; }
    void getUVMap(int mode = CotangentWeight);
    void generateVoronoi(Mesh *voronoi);
    void ComputeVertexNormal();
    void meshFinalized();
    void meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map);
    void scalePoints(int width, int height);
    Eigen::Vector3f &getCentriod() { return centriod; }
    void getVertex(std::vector<Eigen::Vector3f> &vertex_vector) {
        vertex_vector.resize(max_vert_idx);
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it)
            vertex_vector[it->first] = it->second->position;
    }
    std::unique_ptr<std::vector<Eigen::Vector3f>> getVertex() {
        std::unique_ptr<std::vector<Eigen::Vector3f>> vertex_vector(
            new std::vector<Eigen::Vector3f>(max_vert_idx));
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it)
            vertex_vector->at(it->first) = it->second->position;
        return vertex_vector;
    }
    void getEdges(std::vector<EdgePair> &edge_pair);
    void getNeighbourEdges(std::vector<EdgePair> &edge_pair);
    void getFaces();
    Material *getMaterial() { return material; }
    BoundBox &getBoundBox() { return topBoundBox; }
    void buildHierachyBoundBox();
    void updateVertex(std::vector<Eigen::Vector3f> &vertex_vector) {
        centriod.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position = vertex_vector[it->first];
            render_buffer[16 * it->first] = vertex_vector[it->first].x();
            render_buffer[16 * it->first + 1] = vertex_vector[it->first].y();
            render_buffer[16 * it->first + 2] = vertex_vector[it->first].z();
            centriod += vertex_vector[it->first];
        }
        centriod /= vertex_map.size();
        ComputeVertexNormal();
        updateRenderBuffer(NORMAL_UPDATE);
        buildHierachyBoundBox();
    }
    void updateRenderBuffer(int update_mode);
    void getNormal(std::vector<Eigen::Vector3f> &normal_vector);
    void materialParser(std::string &mtl_dir, std::string &mtl_filename);
    void reset();
    ~Mesh() { reset(); }

    // private:
    void boundryEdgeRepair(HalfEdgeEdge *edge, int index);
    void loadObjectFile(const std::string &objFilePath);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(int index);
    std::vector<HalfEdgeFace *> *getAllAdjacentFace(int index);
    // new version with smart pointer
    std::unique_ptr<std::vector<HalfEdgeEdge *>> getAdjacentEdge(int index);
    std::unique_ptr<std::vector<HalfEdgeFace *>> getAdjacentFace(int index);
    void LaplaceBeltramiCompute();
    void GaussBonnetCompute();
    void updateQuadricError(int idx);
    void deleteQuadricError(int idx, std::vector<HalfEdgeEdge *> *edge_set);
    std::vector<int> &getAdjacentVertex(int u, int v);
    void updateEdgePair(EdgePair &ep);
    void updateErrorMap(int idx, std::vector<HalfEdgeEdge *> *edge_set);
    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::map<std::pair<int, int>, HalfEdgeEdge *> edge_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;
    UVInfo uv_map;
    Material *material;
    std::unordered_map<std::string, Material *> materials;
    std::unordered_map<std::string, Component> component_map;

    std::unordered_map<int, Eigen::Matrix4f> error_map;
    std::unordered_set<EdgePair, EdgePairHash> edge_pair;
    std::map<EdgePair, std::vector<int>> quadric_error;
    // std::vector<Operation> operation_log;
    // accelarate render, so we prepare vertex information and face index when
    // mesh finalize
    std::vector<float> render_buffer;
    std::vector<float> uniform_buffer;
    std::unordered_map<std::string,
                       std::unordered_map<std::string, std::vector<int>>>
        triangle_index_buffer;
    std::unordered_map<std::string,
                       std::unordered_map<std::string, std::vector<int>>>
        non_triangle_face_index;
    std::vector<std::vector<int>> faces_index;
    std::vector<Eigen::Vector3f> true_vertex_position;

    std::unordered_map<int, HeatFlowBasedMethod> heat;
    bool enableGlobalIllumination = false;
    Eigen::Vector3f centriod;
    std::vector<MeshGroup> mesh_group;
    coordinate coord;
    Shader coordShader;
    Shader vertexShader;
    Shader edgeShader;
    Shader faceShader;
    Shader GlobalIllumionShader; // ssr
    bool isActive = false;
    bool isSelectMode = false;
    GLuint VAO, VBO;
    GLuint uniformBlock;
    Scene *viewers;
    BoundBox topBoundBox;
    Octree BoundBoxHierarchy;
    int max_vert_idx = 0;
    int max_edge_idx = 0;
    int max_face_idx = 0;
    glm::mat4x4 lightMVP;
    GLuint depthTexture;
    GBuffer gBuffer;
    glm::mat4 model;
    glm::mat4 translation;
    glm::mat4 scale;
    glm::mat4 rotation;
};

#endif
