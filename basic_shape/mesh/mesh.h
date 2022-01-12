#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <map>
#include <unordered_set>
#include <queue>
#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#define LaplaceBeltrami 0
#define GaussBonnet     1
#define UniformWeight         2
#define CotangentWeight       3

struct UVInfo{
    UVInfo(){}
    UVInfo(const UVInfo &uv){
        position = uv.position;
        texture = uv.texture;   
    }
    UVInfo &operator=(const UVInfo &uv){
        position = uv.position;
        texture = uv.texture;
        return *this;
    }
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::VectorXf> texture;
};

struct EdgePair{
    EdgePair(int vert_u, int vert_v): u(vert_u), v(vert_v){}
    EdgePair(const EdgePair &ep){
        u = ep.u;
        v = ep.v;
        newPos = ep.newPos;
        error = ep.error;
        valid = ep.valid;
    }
    EdgePair &operator=(const EdgePair &ep){
        u = ep.u;
        v = ep.v;
        newPos = ep.newPos;
        error = ep.error;
        valid = ep.valid;
        return *this;
    }
    bool operator==(const EdgePair &ep) const{
        return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u);
    }
    bool operator<(const EdgePair &ep) const{
        return error < ep.error;
    }
    int u;
    int v;
    Eigen::Vector3f newPos;
    float error;
    bool valid;
};

struct VectorCmp{
    bool operator()(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) const{
        return (v1.y() > v2.y()) || (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
    }
};

struct EdgePairHash
{
    size_t operator()(const EdgePair &ep) const
    {
        return std::hash<int>()(ep.u) ^ std::hash<int>()(ep.v);
    }
};

class Mesh{
public:
    Mesh(){}
    Mesh(std::string objFilePath){
        loadObjectFile(objFilePath);
    }
    void addMesh(std::string objFilePath){
        loadObjectFile(objFilePath);
    }
    void addVertex(int idx, Eigen::Vector3f &vert);
    void deleteVertex(int idx);
    void edgeContraction(int u, int v, Eigen::Vector3f &newPos, std::vector<int> &adjacent_vert);
    void addFace(int idx, std::vector<int> &vert_idx);
    void MeanCurvature(int mode);
    std::vector<HalfEdgeVertex *> *getMeshBoundry(int index);
    void genLOD(int level);
    void smooth(float lambda, int times);
    void globalSmooth(int mode = CotangentWeight);
    void smooth(int level, bool is_global);
    void render(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    void getUVMap(int mode = CotangentWeight);
    void generateVoronoi(Mesh *voronoi);
    void ComputeVertexNormal();
    void meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map);
    void scalePoints(int width, int height);
    ~Mesh(){
        for(auto it = vertex_map.begin(); it!=vertex_map.end(); ++it)
            delete it->second;
        for(auto it = edge_map.begin(); it!=edge_map.end(); ++it)
            delete it->second;
        for(auto it = face_map.begin(); it!=face_map.end(); ++it)
            delete it->second;       
    }
private:
    void boundryEdgeRepair(HalfEdgeEdge *edge, int index);
    void loadObjectFile(std::string &objFilePath);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(int index);
    void LaplaceBeltramiCompute();
    void GaussBonnetCompute();
    void updateQuadricError(int idx);
    void deleteQuadricError(int idx);
    std::vector<int> &getAdjacentVertex(int u, int v);
    void updateEdgePair(EdgePair &ep);
    void updateErrorMap(int idx, std::vector<HalfEdgeEdge *> *edge_set);
    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::map<std::pair<int, int>, HalfEdgeEdge *> edge_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;
    UVInfo uv_map;

    std::unordered_map<int, Eigen::Matrix4f> error_map;
    std::unordered_set<EdgePair, EdgePairHash> edge_pair;
    std::map<EdgePair, std::vector<int>> quadric_error;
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
