#include "main_editor_viewer.h"
#include "geometry/cube.h"
#include "geometry/mesh/triangle_mesh.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "ui_main_editor.h"
#include <chrono>
using namespace glm;
using namespace Vernon;

void MainEditorViewer::initializeGL() {

    initializeOpenGLFunctions();
    glPointSize(5.0);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LINE_SMOOTH);
    // glEnable(GL_CULL_FACE);
    // glCullFace(GL_BACK);

    glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
    QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
    QSurfaceFormat::setDefaultFormat(sf);
    scene->initScene();
    // initilized default materials
    MaterialFactory::initMaterialFactory();
    VernonTimer::sceneStartup();
}

void MainEditorViewer::paintGL() {

    glClearColor(0.8f, 0.8f, 0.8f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    scene->render();
    // scene->renderEnvironment();
}

void MainEditorViewer::loadObject(string &filename) {
    scene->loadObject(filename);
    update();
}

void MainEditorViewer::setRenderMode(int mode) {
    scene->setRenderMode(mode);
    update();
}

void MainEditorViewer::reconstruct_mesh(std::string &points_cloud_file) {
    scene->loadObject(points_cloud_file, POINTS_CLOUD);
    update();
}

void MainEditorViewer::load_gltf(std::string &gltf_file) {
    GLTF gltf;
    gltf.loadGLTF(gltf_file);
    gltf.addToScene(scene.get());
    update();
}

void MainEditorViewer::get_uvmap() {
    scene->get_uv();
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
    scene->smooth(level, is_global);
    update();
}

void MainEditorViewer::set_subdivision_level(int level) {
    scene->subdivision(level);
    update();
}

void MainEditorViewer::set_level_of_detail(int level) {
    scene->genLOD(level);
    update();
}

void MainEditorViewer::status_update() {
    scene->objectUpdate();
    update();
}

void MainEditorViewer::mousePressEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton) {
        press_pos = event->position();

        if (event->modifiers() == Qt::ShiftModifier) {
            Vernon::VERNON_LOG(Vernon::INFO) << "shift & left click" << endl;
            scene->hitObject(press_pos, true);
        } else if (event->modifiers() == Qt::NoModifier) {
            scene->hitObject(press_pos);
        }
    }
}

void MainEditorViewer::mouseReleaseEvent(QMouseEvent *event) {
    // scene->strokeTerminate();
    scene->releaseCursor();
    update();
}

void MainEditorViewer::mouseMoveEvent(QMouseEvent *event) {
    if (event->modifiers() == Qt::ControlModifier && event->buttons() == Qt::LeftButton) {
        QPointF cur_pos = event->position();
        QPointF prev_pos = press_pos;
        scene->updateCursorMove(cur_pos, prev_pos);
        press_pos = cur_pos;
        // cout<<"move"<<endl;
    } else if (event->buttons() == Qt::LeftButton) {
        QPointF cur_pos = event->position();
        QPointF prev_pos = press_pos;
        scene->cursorMoveCatch(cur_pos, prev_pos);
        press_pos = cur_pos;
    }
    scene->recordCursorPos(event->position());

    update();
}

void MainEditorViewer::keyPressEvent(QKeyEvent *event) {
    int key = event->key();
    if (event->modifiers() == Qt::ControlModifier) {
        switch (key) {
        case Qt::Key_Z:
            Vernon::VERNON_LOG(Vernon::INFO) << "ctl-z press" << endl;
            break;
        case Qt::Key_C:
            Vernon::VERNON_LOG(Vernon::INFO) << "ctl-c press" << endl;
            break;
        case Qt::Key_V:
            Vernon::VERNON_LOG(Vernon::INFO) << "ctl-v press" << endl;
            break;
        case Qt::Key_G:
            cout << "ctl-g press" << endl;
            scene->packSelectedToGroup();
            break;
        case Qt::Key_U:
            scene->unpackSelectedGroup();
            break;
        default:
            Vernon::VERNON_LOG(Vernon::INFO) << "unsupported ctl cmd" << endl;
        }
    }
    switch (key) {
    case Qt::Key_Y: {
        simulation_start();
        break;
    }
    case Qt::Key_W: {
        scene->cameraMove(FORWARD);
        break;
    }
    case Qt::Key_A: {
        scene->cameraMove(LEFT);
        break;
    }
    case Qt::Key_S: {
        scene->cameraMove(BACKWARD);
        break;
    }
    case Qt::Key_D: {
        scene->cameraMove(RIGHT);
        break;
    }
    case Qt::Key_Q: {
        scene->cameraMove(UP);
        break;
    }
    case Qt::Key_E: {
        scene->cameraMove(DOWN);
        break;
    }
    case Qt::Key_Backspace: {
        scene->deleteSelectedGroup();
        break;
    }
    case Qt::Key_L: {
        time_stamp = 0;
        while (time_stamp < 22) {
            auto now = chrono::system_clock::now();
            auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
            // printf("time=%f\n", time_stamp);
            scene->animation->update(time_stamp);
            repaint();
            auto end = chrono::system_clock::now();
            auto end_ms = chrono::duration_cast<chrono::milliseconds>(end.time_since_epoch());
            time_stamp += (end_ms.count() - ms.count()) / 1000.0;
        }
        break;
    }
    case Qt::Key_R: {
        scene->switchCoordinateComponent(Vernon::ROTATE_MODE);
        break;
    }
    case Qt::Key_T: {
        scene->switchCoordinateComponent(Vernon::MOVE_MODE);
        break;
    }
    case Qt::Key_F: {
        scene->switchCoordinateComponent(Vernon::SCALE_MODE);
        break;
    }
    default:
        Vernon::VERNON_LOG(Vernon::INFO) << "unknown key = 0x" << hex << key << endl;
    }
    update();
}

void animitionPlay(MainEditorViewer *window) {
    float fps = window->ui->fps->value();
    double interval = 1000.0 / fps;
    window->scene->initMotion(fps);
    while (true) {
        auto now = chrono::system_clock::now();
        auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
        window->timestamp = ms.count();
        if (window->timestamp - window->prev_timpstamp > static_cast<unsigned long long>(interval)) {
            window->scene->animationPlay(window->timestamp);
            window->repaint();
            window->prev_timpstamp = window->timestamp;
        }
    }
}

void MainEditorViewer::simulation_start() {
    // std::future<void> result = thread_pool.submit(animitionPlay, this);
    // result.get();
    double sim_time = ui->sim_time->value();
    float fps = ui->fps->value();
    double interval = 1000.0 / fps;
    scene->initMotion(fps);
    int times = static_cast<int>(sim_time * fps);
    while (times) {
        auto now = chrono::system_clock::now();
        auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
        timestamp = ms.count();
        if (timestamp - prev_timpstamp > static_cast<unsigned long long>(interval)) {
            scene->animationPlay(time_stamp);
            repaint();
            --times;
            prev_timpstamp = timestamp;
        }
    }
}

void MainEditorViewer::simulation_reset() {
    scene->resetMotion();
    update();
}

void MainEditorViewer::material_apply() {
    // scene->applyMaterial();
    scene->applyPhysicalTrait();
    update();
}

void MainEditorViewer::material_reset() {
    // scene->resetMaterial();
    scene->resetPhysicalTrait();
    update();
}

void MainEditorViewer::property_apply() { status_update(); }

void MainEditorViewer::property_reset() { update(); }

void MainEditorViewer::set_render_option(bool enable_GI) {
    scene->setRenderOption(enable_GI);
    update();
}

void MainEditorViewer::keyReleaseEvent(QKeyEvent *event) {
    if (event->key() == Qt::Key_E) {
        // qDebug() << "e released";
    }
    update();
}

void MainEditorViewer::wheelEvent(QWheelEvent *event) {
    QPointF delta = event->angleDelta();
    scene->updateWheelMove(delta);
    update();
}

void MainEditorViewer::generate_sphere() {
    shared_ptr<Sphere> sphere = make_shared<Sphere>();
    sphere->generateShpere();
    scene->AddObject(sphere);
    update();
}

void MainEditorViewer::generate_cube() {
    shared_ptr<Cube> cube = make_shared<Cube>();
    scene->AddObject(cube);
    update();
}

void MainEditorViewer::generate_plane() {
    shared_ptr<Plane> plane = make_shared<Plane>();
    scene->AddObject(plane);
    update();
}

void MainEditorViewer::active_stroke(Vernon::StrokeType type) {
    scene->activeStroke(type);
    update();
}

MainEditorViewer::~MainEditorViewer() {}
