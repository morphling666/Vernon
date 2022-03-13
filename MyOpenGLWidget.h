#ifndef MYOPENGLWIDGET_H
#define MYOPENGLWIDGET_H

#include "Scene.h"
#include "basic_shape/triangle.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"
#include "voronoi/voronoi.h"
#include <QFileDialog>
#include <QKeyEvent>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

class MyOpenGLWidget : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    explicit MyOpenGLWidget(QWidget *parent = nullptr) : QOpenGLWidget(parent) {
        scene = new Scene(width(), height());
        scene->setCurrentWindow(this);
        // voro = new Voronoi();
        setFocusPolicy(Qt::StrongFocus);
    }
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void loadObject(string &filename);
    void setRenderMode(int mode);
    void reconstruct_mesh(std::string &points_cloud_file);
    void get_uvmap();
    void set_delaunay(bool is_displayed);
    void set_voronoi(bool is_displayed);
    void set_points_count(int count);
    void set_smooth_level(int level, bool is_global);
    void set_level_of_detail(int level);
    void generate_sphere();
    void resizeGL(int w, int h) override { glViewport(0, 0, w, h); }
    ~MyOpenGLWidget();

private:
    Shader sceneShader;
    Shader vertexShader;
    Shader edgeShader;
    Shader faceShader;
    bool active = false;
    unsigned long long timestamp = 0;
    unsigned long long prev_timpstamp = 0;
    Scene *scene;
    Voronoi *voro;
    QPointF press_pos;
    float move_rate = 0.1f;
};

#endif // MYOPENGLWIDGET_H
