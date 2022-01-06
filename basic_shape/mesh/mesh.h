#ifndef MESH_H
#define MESH_H

#include "HalfEdge.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <map>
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


struct MeshInfo{
    MeshInfo(){}
    MeshInfo(const MeshInfo &mesh){
        position = mesh.position;
        normal = mesh.normal;
        texture = mesh.texture;
        face_index = mesh.face_index;
        vertex_map = mesh.vertex_map;
        edge_map = mesh.edge_map;
        face_map = mesh.face_map;
    }
    MeshInfo &operator=(MeshInfo &mesh){
        position = mesh.position;
        normal = mesh.normal;
        texture = mesh.texture;
        face_index = mesh.face_index;
        vertex_map = mesh.vertex_map;
        edge_map = mesh.edge_map;
        face_map = mesh.face_map;
        return *this;
    }
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::Vector3f> normal;
    std::vector<Eigen::VectorXf> texture;
    std::vector<Eigen::Vector3i> face_index;
    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::map<std::pair<int, int>, HalfEdgeEdge *> edge_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;
};

struct UVInfo{
    UVInfo(){}
    UVInfo(const UVInfo &uv){
        position = uv.position;
        texture = uv.texture;   
    }
    UVInfo(const MeshInfo &mesh){
        position = mesh.position;
        texture = mesh.texture;
    }
    UVInfo copy_form_mesh(const MeshInfo &mesh){
        position = mesh.position;
        texture = mesh.texture;
        return *this;
    }
    std::vector<Eigen::Vector3f> position;
    std::vector<Eigen::VectorXf> texture;
};

class Mesh{
public:
    Mesh(){}
    Mesh(std::string objFilePath){
        loadObjectFile(objFilePath);
    }
    Mesh(std::vector<std::string> &objFilePathVector){
        for(auto path: objFilePathVector)
            loadObjectFile(path);
    }
    void addMesh(std::string objFilePath){
        loadObjectFile(objFilePath);
    }
    void addFace(int idx, MeshInfo &obj);
    void addVertex(std::vector<Eigen::Vector3f> &vert);
    void MeanCurvature(int mode);
    void smooth(float lambda, int times);
    void smooth(int level, bool is_global);
    void render(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    void globalSmooth(int mode = CotangentWeight);
    void getUVMap(int mode = CotangentWeight);
private:
    void ComputeVertexNormal(MeshInfo &obj);
    void loadObjectFile(std::string &objFilePath);
    void fixEdge(MeshInfo &obj, HalfEdgeEdge *edge, int index);
    glm::mat4 getTransformMatrix(QOpenGLWidget *window, int screenWidth, int screenHeight);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(MeshInfo &obj, int index);
    void LaplaceBeltramiCompute(MeshInfo &obj);
    void GaussBonnetCompute(MeshInfo &obj);
    std::vector<MeshInfo> object;
    std::vector<UVInfo> uv_map;
    float angleY = 0.0f;
    float angleX = 0.0f;
    float scale = 1.0f;
    float pos_X = 0.0f;
    float pos_Y = 0.0f;
};

struct VectorCmp{
    bool operator()(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) const{
        return (v1.y() > v2.y()) || (abs(v1.y() - v2.y()) < 1e-6 && (v1.x() < v2.x()));
    }
};

class NewMesh{
public:
    NewMesh(){}
    void addVertex(int idx, Eigen::Vector3f &vert);
    void addFace(Eigen::VectorXi &vert_idx);
    void addFace(std::vector<int> &vert_idx);
    void render(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    void generateVoronoi(NewMesh *voronoi);
    void ComputeVertexNormal();
    void meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map);
    ~NewMesh(){
        for(auto it = vertex_map.begin(); it!=vertex_map.end(); ++it)
            delete it->second;
        for(auto it = edge_map.begin(); it!=edge_map.end(); ++it)
            delete it->second;
        for(auto it = face_map.begin(); it!=face_map.end(); ++it)
            delete it->second;       
    }
private:    
    void fixEdge(HalfEdgeEdge *edge, int index);
    glm::mat4 getTransformMatrix(QOpenGLWidget *window, int screenWidth, int screenHeight);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(int index);
    std::unordered_map<int, HalfEdgeVertex *> vertex_map;
    std::map<std::pair<int, int>, HalfEdgeEdge *> edge_map;
    std::unordered_map<int, HalfEdgeFace *> face_map;
    float angleY = 0.0f;
    float angleX = 0.0f;
    float scale = 1.0f;
    float pos_X = 0.0f;
    float pos_Y = 0.0f;
};

#endif
