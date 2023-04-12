#ifndef MAIN_EDITOR_VIEWER_H
#define MAIN_EDITOR_VIEWER_H

#include "Scene.h"
#include "geometry/voronoi/voronoi.h"
#include "main_editor_proxy.h"
#include "utils/gltf.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"
#include "utils/thread_pool.h"

#include <QFileDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QThread>

// QT_BEGIN_NAMESPACE
// namespace Ui {
// class MainEditor;
//}
// QT_END_NAMESPACE

class RenderThread : public QThread {
    Q_OBJECT
public:
    RenderThread(MainEditorViewer *w);
    void run() override;
    ~RenderThread();
    std::mutex render_mutex;
    bool stop_update;

private:
    MainEditorViewer *widget;
    bool is_run;
    // bool stop_update;
public slots:
    void stopExecute();
    void continueExecute();
};

class MainEditorViewer : public QOpenGLWidget, protected QOpenGLFunctions {
    // Q_OBJECT
public:
    explicit MainEditorViewer(Vernon::MainEditorProxy &proxy_, QWidget *parent = nullptr);
    void initializeGL() override;
    void paintGL() override;
    void resizeGL(int w, int h) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void paintEvent(QPaintEvent *event) override;
    void contextMenuEvent(QContextMenuEvent *event) override;
    // void setUI(Ui::MainEditor *main_ui) { ui = main_ui; }
    inline std::unordered_map<int, std::shared_ptr<Vernon::Object>> &getObjects() { return proxy.getObjects(); }
    // Ui::MainEditor *getUI() { return ui; }
    virtual ~MainEditorViewer();

    // Ui::MainEditor *ui;
    Vernon::MainEditorProxy &proxy;
    bool active = false;
    unsigned long long timestamp = 0;
    float time_stamp = 0.0f;
    unsigned long long prev_timpstamp = 0;
    // std::unique_ptr<Vernon::Scene> scene;
    Vernon::Voronoi *voro;
    QPointF press_pos;
    QPointF move_pos;
    QPointF release_pos;
    bool left_drag = false;
    bool right_drag = false;
    bool left_right_drag = false;
    QTimer *timer;
    RenderThread *render_thread;
    QMenu menu;
    std::unordered_map<std::string, uint32_t> cmd_map;
    bool is_run = false;
    // public slots:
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
};

#endif // MAIN_EDITOR_VIEWER_H
