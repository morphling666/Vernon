#include "object.h"
#include <string>
#include <vector>


class Triangle: public Object{
public:
    Triangle(){
        mesh = new Mesh();
    }
	Triangle(std::string objectFilePath){
        mesh = new Mesh(objectFilePath);
	}
    void loadObjectFile(std::string objectFilePath){
        mesh->addMesh(objectFilePath);
    }
    void reconstruct_mesh(std::string &pointsCloudFilePath);
    void generateShpere();
    void render_vertex(QOpenGLShaderProgram &vertexShader);
    void render_edge(QOpenGLShaderProgram &edgeShader);
    void render_face(QOpenGLShaderProgram &faceShader);
    void get_uv();
    void smooth(int level, bool is_global);
    void genLOD(int level);
    ~Triangle(){
        delete mesh;
    }
};
