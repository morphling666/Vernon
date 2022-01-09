#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <map>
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

struct VectorCmp{
    bool operator()(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) const{
        return (v1.y() > v2.y()) || (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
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
    void fixEdge(HalfEdgeEdge *edge, int index);
    void loadObjectFile(std::string &objFilePath);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(int index);
    bool faceExist(std::vector<int> &vert_idx);
    void LaplaceBeltramiCompute();
    void GaussBonnetCompute();

    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::map<std::pair<int, int>, HalfEdgeEdge *> edge_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;
    UVInfo uv_map;

    std::priority_queue<float, std::vector<float>, std::greater<float>> quadric_error;
    float angleY = 0.0f;
    float angleX = 0.0f;
    float scale = 1.0f;
    float pos_X = 0.0f;
    float pos_Y = 0.0f;
};

#endif
