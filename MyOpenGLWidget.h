#ifndef MYOPENGLWIDGET_H
#define MYOPENGLWIDGET_H

#include "Scene.h"
//#include "basic_shape/cube.h"
//#include "basic_shape/plane.h"
//#include "basic_shape/sphere.h"
#include "utils/gltf.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"
#include "geometry/voronoi/voronoi.h"
#include <QFileDialog>
#include <QKeyEvent>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
//#include <QMainWindow>

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MyOpenGLWidget : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    explicit MyOpenGLWidget(QWidget *parent = nullptr) : QOpenGLWidget(parent) {
        scene = new Vernon::Scene(width(), height());
        scene->setCurrentWindow(this);
        // voro = new Voronoi();
        setFocusPolicy(Qt::StrongFocus);
    }
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void loadObject(string &filename);
    void setRenderMode(int mode);
    void reconstruct_mesh(std::string &points_cloud_file);
    void load_gltf(std::string &gltf_file);
    void get_uvmap();
    void set_delaunay(bool is_displayed);
    void set_voronoi(bool is_displayed);
    void set_points_count(int count);
    void set_smooth_level(int level, bool is_global);
    void set_subdivision_level(int level);
    void set_level_of_detail(int level);
    void generate_sphere();
    void generate_cube();
    void generate_plane();
    void status_update();
    void simulation_start();
    void simulation_reset();
    void material_apply();
    void material_reset();
    void property_apply();
    void property_reset();
    void set_render_option(bool enable_GI);
    void active_stroke(Vernon::StrokeType type);
    void setUI(Ui::MainWindow *main_ui) { ui = main_ui; }
    Ui::MainWindow *getUI() { return ui; }
    void resizeGL(int w, int h) override { glViewport(0, 0, w, h); }
    ~MyOpenGLWidget();

private:
    Ui::MainWindow *ui;
    bool active = false;
    unsigned long long timestamp = 0;
    float time_stamp = 0.0f;
    unsigned long long prev_timpstamp = 0;
    Vernon::Scene *scene;
    Vernon::Voronoi *voro;
    QPointF press_pos;
    float move_rate = 0.1f;
};

#endif // MYOPENGLWIDGET_H
