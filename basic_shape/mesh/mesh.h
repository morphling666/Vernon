#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include "Shader.h"
#include "material/material.h"
#include "utils/BVH.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <iostream>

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

#define ThinPlateSpline 0
#define Multiquad 1
#define Biharmonic 2
#define Triharmonic 3

inline float RBFfunction(int mode, float r) {
    float res = 0.0f;
    switch (mode) {
    case ThinPlateSpline:
        res = pow(r, 2) * log(r);
        break;
    case Multiquad:
        res = sqrt(pow(r, 2) * pow(0.1, 2));
        break;
    case Biharmonic:
        res = r;
        break;
    case Triharmonic:
        res = pow(r, 3);
        break;
    default:
        std::cout << "undefined rbf" << std::endl;
        break;
    }
    return res;
}

#define PI 3.1415926

class RBFSurface : public ImplicitSurface {
public:
    RBFSurface(int m, Eigen::VectorXf &l, std::vector<Eigen::Vector3f> &x,
               std::vector<Eigen::Vector3f> &n) {
        mode = m;
        lambda = l;
        points = x;
        normals = n;
    }
    float compute(Eigen::Vector3f &v) {
        int idx = 0;
        float minDist = (v - points[0]).lpNorm<1>();
        for (size_t i = 1; i < normals.size(); ++i) {
            float dist = (v - points[i]).lpNorm<1>();
            if (dist < minDist) {
                minDist = dist;
                idx = i;
            }
        }
        if (minDist > 0.2) {
            return NAN;
        }
        size_t n = lambda.size();
        float px = lambda[n - 4] + lambda[n - 3] * v(0) + lambda[n - 2] * v(1) +
                   lambda[n - 1] * v(2);
        float rbf_sum = 0;
        for (size_t i = 0; i < points.size(); ++i) {
            float r = (v - points[i]).lpNorm<1>();
            rbf_sum += lambda[i] * RBFfunction(mode, r);
        }
        return rbf_sum + px;
    }

private:
    float HausdorffDistance(Eigen::Vector3f &v) {
        float minDist = (v - points[0]).lpNorm<1>();
        for (size_t i = 1; i < normals.size(); ++i) {
            float dist = abs((v - points[i]).lpNorm<1>());
            minDist = (dist < minDist) ? dist : minDist;
        }
        return minDist;
    }
    Eigen::VectorXf lambda;
    std::vector<Eigen::Vector3f> points;
    std::vector<Eigen::Vector3f> normals;
    int mode;
};

class SDFSurface : public ImplicitSurface {
public:
    SDFSurface(std::vector<Eigen::Vector3f> &c,
               std::vector<Eigen::Vector3f> &n) {
        centers = c;
        normals = n;
    }
    float compute(Eigen::Vector3f &v) {
        size_t n = centers.size();
        int idx = 0;
        float minDist = (v - centers[0]).lpNorm<1>();
        for (size_t i = 1; i < n; ++i) {
            float dist = (v - centers[i]).lpNorm<1>();
            if (dist < minDist) {
                minDist = dist;
                idx = i;
            }
        }
        float distance = (v - centers[idx]).dot(normals[idx]);
        //        Eigen::Vector3f z = v - distance * normals[idx];
        //        if(HausdorffDistance(z) < 0.2){
        //            return distance;
        //        }else
        //            return NAN;
        if (minDist < 0.2) {
            return distance;
        } else
            return NAN;
    }

private:
    float HausdorffDistance(Eigen::Vector3f &v) {
        float minDist = (v - centers[0]).lpNorm<1>();
        for (size_t i = 1; i < centers.size(); ++i) {
            float dist = abs((v - centers[i]).lpNorm<1>());
            minDist = (dist < minDist) ? dist : minDist;
        }
        return minDist;
    }
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector3f> centers;
};

class Mesh {
public:
    Mesh() {
        Eigen::Vector3f ka(0.005, 0.005, 0.005);
        Eigen::Vector3f kd(0.5, 0.5, 0.5);
        Eigen::Vector3f ks(0.7937, 0.7937, 0.7937);
        centriod.setZero();
        material = new Material(ka, kd, ks);
        initShader();
    }
    Mesh(std::string objFilePath) {
        Eigen::Vector3f ka(0.005, 0.005, 0.005);
        Eigen::Vector3f kd(0.5, 0.5, 0.5);
        Eigen::Vector3f ks(0.7937, 0.7937, 0.7937);
        material = new Material(ka, kd, ks);
        centriod.setZero();
        loadObjectFile(objFilePath);
        initShader();
    }
    void addMesh(std::string objFilePath) { loadObjectFile(objFilePath); }
    void reconstruct_mesh(std::string &pointsCloudFilePath);
    void generateShpere();
    void generateImplicitSurface(ImplicitSurface *surface);
    void generateImplicitSurface(ImplicitSurface *surface, float iso,
                                 Grid &grid);
    void addVertex(int idx, Eigen::Vector3f &vert);
    void deleteVertex(int idx);
    void edgeContraction(int u, int v, Eigen::Vector3f &newPos,
                         std::vector<int> &adjacent_vert);
    void addFace(int idx, std::vector<int> &vert_idx);
    void addScene(Scene *scene) { viewers = scene; }
    void deleteFace(int idx);
    void MeanCurvature(int mode);
    void applyMaterial(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse,
                       Eigen::Vector3f &specular, PhysicalTraits trait,
                       BoundBoxType box_type, Object *obj);
    void resetMaterial();
    void initShader();
    std::vector<HalfEdgeVertex *> *getMeshBoundry(int index);
    void genLOD(int level);
    void smooth(float lambda, int times);
    void globalSmooth(int mode = CotangentWeight);
    void smooth(int level, bool is_global);
    void render_vertex();
    void render_edge();
    void render_normal();
    void render_face();
    void render_coordinate();
    void render(int renderMode);
    void getUVMap(int mode = CotangentWeight);
    void generateVoronoi(Mesh *voronoi);
    void ComputeVertexNormal();
    void meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map);
    void scalePoints(int width, int height);
    Eigen::Vector3f &getCentriod() { return centriod; }
    void getVertex(std::vector<Eigen::Vector3f> &vertex_vector) {
        vertex_vector.resize(max_vert_idx);
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it)
            vertex_vector[it->first] = it->second->position;
    }
    void getEdges(std::vector<EdgePair> &edge_pair);
    void getNeighbourEdges(std::vector<EdgePair> &edge_pair);
    void getFaces(std::vector<std::vector<int>> &faces_index);
    Material *getMaterial() { return material; }
    BoundBox &getBoundBox() {
        //        if(box.isInit)
        //            return box;
        std::vector<Eigen::Vector3f> points;
        getVertex(points);
        box.buildBox(points);
        return box;
    }
    void updateVertex(std::vector<Eigen::Vector3f> &vertex_vector) {
        centriod.setZero();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            it->second->position = vertex_vector[it->first];
            centriod += vertex_vector[it->first];
        }
        centriod /= vertex_map.size();
        ComputeVertexNormal();
    }
    ~Mesh() {
        delete material;
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it)
            delete it->second;
        for (auto it = edge_map.begin(); it != edge_map.end(); ++it)
            delete it->second;
        for (auto it = face_map.begin(); it != face_map.end(); ++it)
            delete it->second;
    }

private:
    void boundryEdgeRepair(HalfEdgeEdge *edge, int index);
    void loadObjectFile(std::string &objFilePath);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(int index);
    std::vector<HalfEdgeFace *> *getAllAdjacentFace(int index);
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
    BoundBox box;

    std::unordered_map<int, Eigen::Matrix4f> error_map;
    std::unordered_set<EdgePair, EdgePairHash> edge_pair;
    std::map<EdgePair, std::vector<int>> quadric_error;
    // std::vector<Operation> operation_log;
    Eigen::Vector3f centriod;
    coordinate coord;
    Shader coordShader;
    Shader vertexShader;
    Shader edgeShader;
    Shader faceShader;
    bool isActive = false;
    bool isSelectMode = false;
    Scene *viewers;
    int max_vert_idx = 0;
    int max_edge_idx = 0;
    int max_face_idx = 0;
    float angleY = 0.0f;
    float angleX = 0.0f;
    float scale = 1.0f;
    float pos_X = 0.0f;
    float pos_Y = 0.0f;
};

#endif
