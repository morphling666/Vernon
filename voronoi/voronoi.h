#ifndef VORONOI_H
#define VORONOI_H

#include "AVL.h"
#include "basic_shape/mesh/polygon_mesh.h"
#include <functional>
#include <queue>
#include <vector>

using namespace std;
using namespace Eigen;

#define DELAUNAY 1
#define VORONOI 2
namespace Vernon {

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
