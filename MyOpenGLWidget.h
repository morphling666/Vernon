#ifndef MYOPENGLWIDGET_H
#define MYOPENGLWIDGET_H

#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QFileDialog>
#include <QKeyEvent>
#include "Scene.h"
#include "basic_shape/triangle.h"
#include "voronoi/voronoi.h"
#include "utils/marching_cubes.h"
#include "utils/kdtree.h"
#include "utils/graph.h"
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

class MyOpenGLWidget: public QOpenGLWidget,protected QOpenGLFunctions{
public:
    explicit MyOpenGLWidget(QWidget *parent = nullptr): QOpenGLWidget(parent){
        scene = new Scene(width(), height());
        scene->setCurrentWindow(this);
        voro = new Voronoi();
        setFocusPolicy(Qt::StrongFocus);
        projection = glm::mat4(1.0f);
        //float ratio = (float)this->width() / this->height();
        float ratio = 1.0f;
        projection = glm::perspective(glm::radians(45.0f), ratio, 0.1f, 100.0f);
        view = glm::mat4(1.0f);
        view = glm::translate(view, glm::vec3(0.0f, -0.1f, -3.0f));
        rotate = glm::mat4(1.0f);
        Eigen::Vector3f pos(0, 20, 20);
        Eigen::Vector3f intensity(500,500,500);

        Light default_light(intensity, pos);
        scene->AddLight(default_light);

//        vector<Eigen::Vector3f> v;
//        v.emplace_back(Eigen::Vector3f(6.27, 5.50, 0.0));
//        v.emplace_back(Eigen::Vector3f(1.24, -2.86, 0.0));
//        v.emplace_back(Eigen::Vector3f(17.05, -12.79, 0.0));
//        v.emplace_back(Eigen::Vector3f(-6.88, -5.40, 0.0));
//        v.emplace_back(Eigen::Vector3f(-2.96, -0.5, 0.0));
//        v.emplace_back(Eigen::Vector3f(7.75, -22.68, 0.0));
//        v.emplace_back(Eigen::Vector3f(10.8, -5.03, 0.0));
//        v.emplace_back(Eigen::Vector3f(-4.6, -10.55, 0.0));
//        v.emplace_back(Eigen::Vector3f(-4.96, 12.61, 0.0));
//        v.emplace_back(Eigen::Vector3f(1.75, 12.26, 0.0));
//        v.emplace_back(Eigen::Vector3f(15.31, -13.16, 0.0));
//        v.emplace_back(Eigen::Vector3f(7.83, 15.70, 0.0));
//        v.emplace_back(Eigen::Vector3f(14.63, -0.35, 0.0));
//        KdTree tree(v);
//        tree.printNode();
//        Eigen::Vector3f node(-1, -5, 0.0);
//        tree.kNN(1.0f, 3, node);
//        Graph g;
//        vector<EdgeNode> v;
//        v.emplace_back(EdgeNode(0,1,7));
//        v.emplace_back(EdgeNode(1,0,7));
//        v.emplace_back(EdgeNode(1,2,8));
//        v.emplace_back(EdgeNode(2,1,8));
//        v.emplace_back(EdgeNode(0,3,5));
//        v.emplace_back(EdgeNode(3,0,5));
//        v.emplace_back(EdgeNode(1,4,7));
//        v.emplace_back(EdgeNode(4,1,7));
//        v.emplace_back(EdgeNode(2,4,5));
//        v.emplace_back(EdgeNode(4,2,5));
//        v.emplace_back(EdgeNode(3,4,15));
//        v.emplace_back(EdgeNode(4,3,15));
//        v.emplace_back(EdgeNode(3,5,6));
//        v.emplace_back(EdgeNode(5,3,6));
//        v.emplace_back(EdgeNode(4,5,8));
//        v.emplace_back(EdgeNode(5,4,8));
//        v.emplace_back(EdgeNode(4,6,9));
//        v.emplace_back(EdgeNode(6,4,9));
//        v.emplace_back(EdgeNode(5,6,11));
//        v.emplace_back(EdgeNode(6,5,11));
//        for(int i=0;i<v.size();++i)
//            g.addEdge(v[i]);
//        g.MST();
    }
    void transformInit(QOpenGLShaderProgram &shader);
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent * event) override;
    void mouseMoveEvent(QMouseEvent * event) override;
    void wheelEvent(QWheelEvent * event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void addObject(string &filename);
    void setRenderMode(int mode);
    void reconstruct_mesh(std::string &points_cloud_file);
    void get_uvmap();
    void set_delaunay(bool is_displayed);
    void set_voronoi(bool is_displayed);
    void set_points_count(int count);
    void set_smooth_level(int level, bool is_global);
    void set_level_of_detail(int level);
    void generate_sphere();
    void resizeGL(int w, int h) override{
        glViewport(0,0,w,h);
    }
    ~MyOpenGLWidget();
private:
    //QOpenGLShaderProgram shaderProgram;
    QOpenGLShaderProgram sceneShader;
    QOpenGLShaderProgram vertexShader;
    QOpenGLShaderProgram edgeShader;
    QOpenGLShaderProgram faceShader;
    bool active = false;
    unsigned long long timestamp = 0;
    unsigned long long prev_timpstamp = 0;
    Scene *scene;
    Voronoi *voro;
    QPointF press_pos;
    glm::mat4x4 projection;
    glm::mat4x4 view;
    glm::mat4x4 rotate;
};

#endif // MYOPENGLWIDGET_H
