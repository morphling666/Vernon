#ifndef VORONOI_H
#define VORONOI_H

#include "AVL.h"
#include "geometry/mesh/polygon_mesh.h"
#include <functional>
#include <queue>
#include <vector>

using namespace std;
using namespace Eigen;

#define DELAUNAY 1
#define VORONOI 2
namespace Vernon {

struct Triangle {
    std::unordered_map<int, Eigen::Vector3f> vertex;
    std::vector<std::pair<int, int>> edge;
    std::vector<vector<int>> face;
};

// divide-and-conquer implementation
class DelaunayVoronoi2D {
public:
    DelaunayVoronoi2D();
    DelaunayVoronoi2D(std::vector<Vector3f> &points);
    std::shared_ptr<PolygonMesh> &getDelanuaryMesh();
    std::shared_ptr<PolygonMesh> &getVoronoiMesh();
protected:
    void generateDefault(std::vector<Vector3f> &points);
    void generateFast(std::vector<Vector3f> &points);
    std::shared_ptr<PolygonMesh> DelaunayMesh;
    std::shared_ptr<PolygonMesh> VoronoiMesh;
private:
    Triangle *generateDelaunay(int left, int right, std::vector<Vector3f> &points);
    Triangle *mergeDelaunay(Triangle *left, Triangle *right);
};


struct Event {
    Event() {}
    Event(Eigen::Vector3f &o, float y, AVLNode *node1, AVLNode *node2,
          AVLNode *node3)
        : left(node1), middle(node2), right(node3), center(o), lowest_y(y) {}
    Event(const Event &e) {
        center = e.center;
        lowest_y = e.lowest_y;
        left = e.left;
        middle = e.middle;
        right = e.right;
    }
    Event &operator=(const Event &e) {
        center = e.center;
        lowest_y = e.lowest_y;
        left = e.left;
        middle = e.middle;
        right = e.right;
        return *this;
    }
    bool operator<(const Event &e) const {
        if (abs(e.lowest_y - lowest_y) < 1e-6) {
            return center.y() < e.center.y();
        }
        return lowest_y < e.lowest_y;
    }
    AVLNode *left;
    AVLNode *middle;
    AVLNode *right;
    Eigen::Vector3f center;
    float lowest_y;
};

struct VoronoiEdge {
    VoronoiEdge() { is_finished = false; }
    Eigen::Vector3f end_point;
    bool is_finished;
};

// floor-sweep implementation
class Voronoi {
public:
    Voronoi() {
        BeachLine = new AVL();
        DelaunayMesh = new PolygonMesh();
        VoronoiMesh = new PolygonMesh();
        display_mode = 0;
    }
    void randomMovePoints();
    void genRandomPoint(QOpenGLWidget *window, size_t number);
    // void setupCallback(GLFWwindow *window){
    //     GLFWCallbackWrapper::SetApplication(this);
    //     glfwSetMouseButtonCallback(window,
    //     GLFWCallbackWrapper::mouseCallback);
    //     //glfwSetCursorPosCallback(window,GLFWCallbackWrapper::cursorCallback);
    // }
    void genDVPair();
    void genDVPair(std::vector<Eigen::Vector3f> &points);
    PolygonMesh *getDelaunay() { return DelaunayMesh; }
    PolygonMesh *getVoronoi() { return VoronoiMesh; }
    void improveMesh();
    void generate(float guideline);
    void drawPoints(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    void setDisplay(bool is_displayed, int mode);
    void draw(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    void drawBeachLine(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    // void getPoints(GLFWwindow *window, int button, int action, int mods);
    // void getBeachLine(GLFWwindow *window, double x, double y);
    ~Voronoi() {
        delete BeachLine;
        delete DelaunayMesh;
        delete VoronoiMesh;
    }

private:
    void resetRuntimeResource();
    void addCircleEvent(AVLNode *node);
    void processVertex(Vector3f &v, int i);
    void processVertex(Eigen::Vector3f &v);
    void processEvent(int idx);
    void deleteEvents(AVLNode *node);
    std::map<Eigen::Vector3f, int, VectorCmp> points_map;
    std::map<std::pair<int, int>, VoronoiEdge *> edges_map;
    std::vector<Eigen::Vector3f> centers;
    std::priority_queue<Event> events;
    std::vector<AVLNode *> node_list;
    AVL *BeachLine;
    PolygonMesh *DelaunayMesh;
    PolygonMesh *VoronoiMesh;
    float guideline;
    int display_mode;
};


}

#endif
