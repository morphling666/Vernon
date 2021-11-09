#include "HalfEdge.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <map>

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
    void addFace(int idx, MeshInfo &obj);
    void addVertex(std::vector<Eigen::Vector3f> &vert);
private:
    void ComputeVertexNormal(MeshInfo &obj);
    void loadObjectFile(std::string &objFilePath);
    void fixEdge(MeshInfo &obj, HalfEdgeEdge *edge, int index);
    std::vector<HalfEdgeEdge *> *getAllAdjacentEdge(MeshInfo &obj, int index);
    std::vector<MeshInfo> object;
};