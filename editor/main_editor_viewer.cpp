#include "main_editor_viewer.h"
#include "geometry/cube.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "ui_main_editor.h"
#include <QContextMenuEvent>
#include <QThread>
#include <QTimer>
#include <chrono>
using namespace glm;
using namespace Vernon;

RenderThread::RenderThread(MainEditorViewer *w) : QThread(), widget(w) {
    is_run = true;
    stop_update = false;
}
void RenderThread::run() {
    widget->makeCurrent();
    while (is_run) {
        std::lock_guard<std::mutex> render_lock(render_mutex);
        if (!stop_update) {
            widget->paintGL();
        }
    }
    widget->doneCurrent();
}

void RenderThread::stopExecute() {
    // printf("compose start\n");
    std::lock_guard<std::mutex> render_lock(render_mutex);
    stop_update = true;
}

void RenderThread::continueExecute() {
    // printf("compose end\n");
    std::lock_guard<std::mutex> render_lock(render_mutex);
    stop_update = false;
}

RenderThread::~RenderThread() { quit(); }

MainEditorViewer::MainEditorViewer(QWidget *parent) : QOpenGLWidget(parent), proxy(this), menu(this) {
    // scene = make_unique<Vernon::Scene>(width(), height());
    // scene->setCurrentWindow(this);
    setFocusPolicy(Qt::StrongFocus);

    timer = new QTimer(this);
    render_thread = new RenderThread(this);
    connect(timer, SIGNAL(timeout()), this, SLOT(repaint()));
    uint32_t id = 0;
    cmd_map[SLOT(loadObject())] = id++;
    cmd_map[SLOT(setRenderMode)] = id++;
    cmd_map[SLOT(reconstruct_mesh)] = id++;
    cmd_map[SLOT(load_gltf)] = id++;
    cmd_map[SLOT(get_uvmap)] = id++;
    cmd_map[SLOT(set_delaunay)] = id++;
    cmd_map[SLOT(set_voronoi)] = id++;
    cmd_map[SLOT(set_points_count)] = id++;
    cmd_map[SLOT(set_smooth_level)] = id++;
    cmd_map[SLOT(set_subdivision_level)] = id++;

    cmd_map[SLOT(set_level_of_detail)] = id++;
    cmd_map[SLOT(generate_sphere)] = id++;
    cmd_map[SLOT(generate_cube)] = id++;
    cmd_map[SLOT(generate_plane)] = id++;
    cmd_map[SLOT(status_update)] = id++;
    cmd_map[SLOT(simulation_start)] = id++;

    cmd_map[SLOT(simulation_reset)] = id++;
    cmd_map[SLOT(material_apply)] = id++;
    cmd_map[SLOT(material_reset)] = id++;
    cmd_map[SLOT(property_apply)] = id++;
    cmd_map[SLOT(property_reset)] = id++;
    cmd_map[SLOT(set_render_option)] = id++;
    cmd_map[SLOT(active_stroke)] = id++;
    menu.addAction(QString("ObjectMode"));
    menu.addAction(QString("VertexMode"));
    menu.addAction(QString("EdgeMode"));
    menu.addAction(QString("FaceMode"));
}

void MainEditorViewer::initializeGL() {
    initializeOpenGLFunctions();
    // glPointSize(5.0);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LINE_SMOOTH);
    // glEnable(GL_CULL_FACE);
    // glCullFace(GL_BACK);
    glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
    QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
    QSurfaceFormat::setDefaultFormat(sf);

    proxy.initScene();
}

void MainEditorViewer::paintGL() { proxy.render(); }

void MainEditorViewer::paintEvent(QPaintEvent *event) { QOpenGLWidget::paintEvent(event); }

void MainEditorViewer::loadObject(string &filename) {
    proxy.loadObject(filename);
    update();
}

void MainEditorViewer::setRenderMode(int mode) {
    proxy.setRenderMode(mode);
    update();
}

void MainEditorViewer::reconstruct_mesh(std::string &points_cloud_file) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(loadObject)]), points_cloud_file, POINTS_CLOUD);
    // scene->loadObject(points_cloud_file, POINTS_CLOUD);
    update();
}

void MainEditorViewer::load_gltf(std::string &gltf_file) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(load_gltf)]), gltf_file);
    // GLTF gltf;
    // gltf.loadGLTF(gltf_file);
    // gltf.addToScene(scene.get());
    update();
}

void MainEditorViewer::get_uvmap() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(get_uvmap)]));
    // scene->get_uv();
    update();
}

void MainEditorViewer::set_delaunay(bool is_displayed) {
    voro->setDisplay(is_displayed, DELAUNAY);
    update();
}

void MainEditorViewer::set_voronoi(bool is_displayed) {
    voro->setDisplay(is_displayed, VORONOI);
    update();
}

void MainEditorViewer::set_points_count(int count) {
    voro->genRandomPoint(this, count);
    update();
}

void MainEditorViewer::set_smooth_level(int level, bool is_global) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(set_smooth_level)]), level, is_global);
    // scene->smooth(level, is_global);
    update();
}

void MainEditorViewer::set_subdivision_level(int level) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(set_subdivision_level)]), level);
    // scene->subdivision(level);
    update();
}

void MainEditorViewer::set_level_of_detail(int level) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(set_level_of_detail)]), level);
    // scene->genLOD(level);
    update();
}

void MainEditorViewer::status_update() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(objectUpdate)]));
    // scene->objectUpdate();
    update();
}

void MainEditorViewer::contextMenuEvent(QContextMenuEvent *event) {
    QAction *selectedItem = menu.exec(event->globalPos());
    if (selectedItem) {
        // something was chosen, do stuff
        QString act = selectedItem->text();
        if (act == "VertexMode") {
            proxy.setEditMode(VertexEditMode);
        } else if (act == "EdgeMode") {
            proxy.setEditMode(EdgeEditMode);
        } else if (act == "FaceMode") {
            proxy.setEditMode(FaceEditMode);
        } else if (act == "ObjectMode") {
            proxy.setEditMode(ObjectEditMode);
        }
    }
}

void MainEditorViewer::mousePressEvent(QMouseEvent *event) {
    const VernonVector2 pos(event->position().x(), event->position().y());
    proxy.step<const VernonVector2 &>(VernonMouseEvent(event->modifiers(), event->buttons(), MousePress), pos);
    /*press_pos = event->position();
    move_pos = press_pos;
    if (event->button() == Qt::LeftButton) {
        if (event->modifiers() == Qt::ShiftModifier) {
            scene->hitObject(press_pos, true);
        } else if (event->modifiers() == Qt::NoModifier) {
            scene->hitObject(press_pos);
            left_drag = true;
        }
    } else if (event->button() == Qt::RightButton) {
        if (event->modifiers() == Qt::NoModifier) {
            right_drag = true;
        }
    }*/
}

void MainEditorViewer::mouseReleaseEvent(QMouseEvent *event) {
    const VernonVector2 pos(event->position().x(), event->position().y());
    proxy.step<const VernonVector2 &>(VernonMouseEvent(event->modifiers(), event->buttons(), MouseRelease), pos);
    //    release_pos = event->position();
    //    if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
    //        // Rect rect = release_pos - press_pos;
    //        // scene->getCamera()->selectRegion(rect);
    //    }
    //    // scene->strokeTerminate();
    //    scene->releaseCursor();
    //    left_drag = false;
    //    right_drag = false;
    //    left_right_drag = false;
    update();
}

void MainEditorViewer::mouseMoveEvent(QMouseEvent *event) {
    const VernonVector2 pos(event->position().x(), event->position().y());
    proxy.step<const VernonVector2 &>(VernonMouseEvent(event->modifiers(), event->buttons(), MouseMove), pos);
    //    QPointF cur_pos = event->position();
    //    QPointF prev_pos = move_pos;
    //    QPointF screen_offset = cur_pos - prev_pos;
    //    if (event->buttons() == Qt::LeftButton) {
    //        if (event->modifiers() == Qt::ControlModifier) {
    //            scene->updateCursorMove(cur_pos, prev_pos);
    //            // cout<<"move"<<endl;
    //        } else if (event->modifiers() == Qt::NoModifier) {
    //            scene->cursorMoveCatch(cur_pos, prev_pos);
    //            if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
    //                scene->getCamera()->moveOnDirection(
    //                    Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
    //            }
    //        }
    //    } else if (event->buttons() == Qt::RightButton) {
    //        if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
    //            scene->getCamera()->rotateView(Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() /
    //            height()));
    //        } else if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
    //            scene->getCamera()->moveOnPlane(
    //                Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
    //        }
    //    }
    //    move_pos = cur_pos;
    //    scene->recordCursorPos(event->position());
    update();
}

void MainEditorViewer::keyPressEvent(QKeyEvent *event) {
    proxy.step(VernonKeyboardEvent(event->modifiers(), event->key(), KeyPress));
    //    int key = event->key();
    //    if (event->modifiers() == Qt::ControlModifier) {
    //        switch (key) {
    //        case Qt::Key_Z:
    //            Vernon::VERNON_LOG(Vernon::INFO) << "ctl-z press" << endl;
    //            break;
    //        case Qt::Key_C:
    //            Vernon::VERNON_LOG(Vernon::INFO) << "ctl-c press" << endl;
    //            break;
    //        case Qt::Key_V:
    //            Vernon::VERNON_LOG(Vernon::INFO) << "ctl-v press" << endl;
    //            break;
    //        case Qt::Key_G:
    //            cout << "ctl-g press" << endl;
    //            scene->packSelectedToGroup();
    //            break;
    //        case Qt::Key_U:
    //            scene->unpackSelectedGroup();
    //            break;
    //        default:
    //            Vernon::VERNON_LOG(Vernon::INFO) << "unsupported ctl cmd" << endl;
    //        }
    //    } else if (event->modifiers() == Qt::AltModifier) {
    //        switch (key) {
    //        case Qt::Key_1:
    //            scene->setActiveCamera("Default Viewer");
    //            break;
    //        case Qt::Key_2:
    //            scene->setActiveCamera("Front Viewer");
    //            break;
    //        case Qt::Key_3:
    //            scene->setActiveCamera("Back Viewer");
    //            break;
    //        case Qt::Key_4:
    //            scene->setActiveCamera("Left Viewer");
    //            break;
    //        case Qt::Key_5:
    //            scene->setActiveCamera("Right Viewer");
    //            break;
    //        case Qt::Key_6:
    //            scene->setActiveCamera("Top Viewer");
    //            break;
    //        case Qt::Key_7:
    //            scene->setActiveCamera("Bottom Viewer");
    //            break;
    //        default:
    //            std::cout << "unsupported alt cmd" << endl;
    //        }
    //    }
    //    switch (key) {
    //    case Qt::Key_Y: {
    //        simulation_start();
    //        break;
    //    }
    //    case Qt::Key_W: {
    //        scene->cameraMove(FORWARD);
    //        break;
    //    }
    //    case Qt::Key_A: {
    //        scene->cameraMove(LEFT);
    //        break;
    //    }
    //    case Qt::Key_S: {
    //        scene->cameraMove(BACKWARD);
    //        break;
    //    }
    //    case Qt::Key_D: {
    //        scene->cameraMove(RIGHT);
    //        break;
    //    }
    //    case Qt::Key_Q: {
    //        scene->cameraMove(UP);
    //        break;
    //    }
    //    case Qt::Key_E: {
    //        scene->cameraMove(DOWN);
    //        break;
    //    }
    //    case Qt::Key_Backspace: {
    //        scene->deleteSelectedGroup();
    //        break;
    //    }
    //    case Qt::Key_L: {
    //        time_stamp = 0;
    //        while (time_stamp < 22) {
    //            auto now = chrono::system_clock::now();
    //            auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
    //            // printf("time=%f\n", time_stamp);
    //            scene->animation->update(time_stamp);
    //            repaint();
    //            auto end = chrono::system_clock::now();
    //            auto end_ms = chrono::duration_cast<chrono::milliseconds>(end.time_since_epoch());
    //            time_stamp += (end_ms.count() - ms.count()) / 1000.0;
    //        }
    //        break;
    //    }
    //    case Qt::Key_R: {
    //        scene->switchCoordinateComponent(Vernon::ROTATE_MODE);
    //        break;
    //    }
    //    case Qt::Key_T: {
    //        scene->switchCoordinateComponent(Vernon::MOVE_MODE);
    //        break;
    //    }
    //    case Qt::Key_F: {
    //        scene->switchCoordinateComponent(Vernon::SCALE_MODE);
    //        break;
    //    }
    //    case Qt::Key_B: {
    //        /*context()->moveToThread(render_thread);
    //        connect(this, SIGNAL(aboutToCompose()), render_thread, SLOT(stopExecute()));
    //        connect(this, SIGNAL(frameSwapped()), render_thread, SLOT(continueExecute()));

    //        render_thread->start();*/
    //        timer->start(30);
    //        break;
    //    }
    //    case Qt::Key_N: {
    //        timer->stop();
    //        break;
    //    }
    //    default:
    //        Vernon::VERNON_LOG(Vernon::INFO) << "unknown key = 0x" << hex << key << endl;
    //    }
    update();
}

void animitionPlay(MainEditorViewer *window) {
    //    float fps = window->ui->fps->value();
    //    double interval = 1000.0 / fps;
    //    window->scene->initMotion(fps);
    //    while (true) {
    //        auto now = chrono::system_clock::now();
    //        auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
    //        window->timestamp = ms.count();
    //        if (window->timestamp - window->prev_timpstamp > static_cast<unsigned long long>(interval)) {
    //            window->scene->animationPlay(window->timestamp);
    //            window->repaint();
    //            window->prev_timpstamp = window->timestamp;
    //        }
    //    }
}

void MainEditorViewer::simulation_start() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(simulation_start)]));

    //    double sim_time = ui->sim_time->value();
    //    float fps = ui->fps->value();
    //    double interval = 1000.0 / fps;
    //    scene->initMotion(fps);
    //    int times = static_cast<int>(sim_time * fps);
    //    while (times) {
    //        auto now = chrono::system_clock::now();
    //        auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
    //        timestamp = ms.count();
    //        if (timestamp - prev_timpstamp > static_cast<unsigned long long>(interval)) {
    //            scene->animationPlay(time_stamp);
    //            repaint();
    //            --times;
    //            prev_timpstamp = timestamp;
    //        }
    //    }
}

void MainEditorViewer::simulation_reset() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(simulation_reset)]));
    // scene->resetMotion();
    update();
}

void MainEditorViewer::material_apply() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(material_apply)]));
    // scene->applyMaterial();
    // scene->applyPhysicalTrait();
    update();
}

void MainEditorViewer::material_reset() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(material_reset)]));
    // scene->resetMaterial();
    // scene->resetPhysicalTrait();
    update();
}

void MainEditorViewer::property_apply() {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(status_update)]));
    // status_update();
}

void MainEditorViewer::property_reset() { update(); }

void MainEditorViewer::set_render_option(bool enable_GI) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(set_render_option)]), enable_GI);
    // scene->setRenderOption(enable_GI);
    update();
}

void MainEditorViewer::keyReleaseEvent(QKeyEvent *event) {
    proxy.step(VernonKeyboardEvent(event->modifiers(), event->key(), KeyRelease));
    update();
}

void MainEditorViewer::wheelEvent(QWheelEvent *event) {
    const VernonVector2 delta(event->angleDelta().x(), event->angleDelta().y());
    proxy.step<const VernonVector2 &>(VernonWheelEvent(), delta);

    update();
}

void MainEditorViewer::generate_sphere() {
    proxy.createBasicObject(Vernon::MeshSphere);
    update();
}

void MainEditorViewer::generate_cube() {
    proxy.createBasicObject(Vernon::MeshCube);
    update();
}

void MainEditorViewer::generate_plane() {
    proxy.createBasicObject(Vernon::MeshPlane);
    update();
}

void MainEditorViewer::active_stroke(Vernon::StrokeType type) {
    proxy.step(VernonCommandEvent(cmd_map[SLOT(active_stroke)]), type);
    // scene->activeStroke(type);
    update();
}

MainEditorViewer::~MainEditorViewer() {
    delete timer;
    delete render_thread;
}
