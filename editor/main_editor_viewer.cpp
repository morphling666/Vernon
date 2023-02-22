#include "main_editor_viewer.h"
#include "geometry/cube.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "ui_main_editor.h"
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

MainEditorViewer::MainEditorViewer(QWidget *parent) : QOpenGLWidget(parent) {
    scene = make_unique<Vernon::Scene>(width(), height());
    scene->setCurrentWindow(this);
    setFocusPolicy(Qt::StrongFocus);
    // proxy.setProxy(this);
    timer = new QTimer(this);
    render_thread = new RenderThread(this);
    connect(timer, SIGNAL(timeout()), this, SLOT(repaint()));
}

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
    // proxy.initScene();
    scene->initScene();
    // initilized default materials
    MaterialFactory::initMaterialFactory();
    // default light
    //    Eigen::Vector3f pos(0, 80, 80);
    //    Eigen::Vector3f intensity(5000, 5000, 5000);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(intensity, lightDir, pos));
    // cave light
    //     Eigen::Vector3f pos(-0.45, 5.40507, 0.637043);
    //     Eigen::Vector3f radiance(20, 20, 20);
    //     Eigen::Vector3f lightDir(0.39048811, -0.89896828, 0.19843153);
    //     unique_ptr<DirectionalLight> default_light(
    //            new DirectionalLight(radiance, lightDir, pos));

    // pbr light
    //    Eigen::Vector3f pos(30, 30, 30);
    //    Eigen::Vector3f radiance(100, 100, 100);
    //    Eigen::Vector3f lightDir(-1, -1, -1);
    //    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));

    Eigen::Vector3f pos(0, 300, 300);
    Eigen::Vector3f intensity(10000, 10000, 10000);
    Eigen::Vector3f radiance(2, 2, 2);
    Eigen::Vector3f lightDir(0, -1, -1);
    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    // spolt light
    //    unique_ptr<SpotLight> default_light(new SpotLight(Eigen::Vector3f(0, 300, 300),
    //                                                      Eigen::Vector3f(0, -1, -1),
    //                                                      Eigen::Vector3f(9000, 9000, 9000),
    //                                                      glm::cos(glm::radians(12.5f)),
    //                                                      glm::cos(glm::radians(17.5f))));
    // terrain light
    //    Eigen::Vector3f pos(0, 300, 300);
    //    Eigen::Vector3f radiance(5, 5, 5);
    //    Eigen::Vector3f lightDir(0, -1, -1);
    //    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    scene->AddLight(std::move(default_light));

    float near = 0.1;
    float far = 1000.0f;
    // default camera
    std::unique_ptr<PerspectiveCamera> default_camera =
        std::make_unique<PerspectiveCamera>(Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero());
    default_camera->setPerspective(45.0f, width(), height(), near, far);

    std::unique_ptr<OrthographicCamera> front_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, 1000.0f), Eigen::Vector3f::Zero());
    front_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> back_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(0.0f, 0.0f, -1000.0f), Eigen::Vector3f::Zero());
    back_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> left_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(-1000.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    left_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> right_viewer =
        std::make_unique<OrthographicCamera>(Eigen::Vector3f(1000.0f, 0.0f, 0.0f), Eigen::Vector3f::Zero());
    right_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> top_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, 1000.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, -1.0));
    top_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    std::unique_ptr<OrthographicCamera> bottom_viewer = std::make_unique<OrthographicCamera>(
        Eigen::Vector3f(0.0f, -1000.0f, 0.0f), Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0, 0.0, 1.0));
    bottom_viewer->setOrth(-width() / 2.0, width() / 2.0, -height() / 2.0, height() / 2.0, near, far);

    scene->addCamera(std::move(default_camera), "Default Viewer");
    scene->addCamera(std::move(front_viewer), "Front Viewer");
    scene->addCamera(std::move(back_viewer), "Back Viewer");
    scene->addCamera(std::move(left_viewer), "Left Viewer");
    scene->addCamera(std::move(right_viewer), "Right Viewer");
    scene->addCamera(std::move(top_viewer), "Top Viewer");
    scene->addCamera(std::move(bottom_viewer), "Bottom Viewer");

    scene->setActiveCamera("Default Viewer");
    // cave camera
    // std::unique_ptr<Camera> cave_camera = std::make_unique<Camera>(Eigen::Vector3f(4.18927, 1.0313, 2.07331),
    //                                                               Eigen::Vector3f(2.92191, 0.98, 1.55037));
    //     camera.position = Eigen::Vector3f(4.18927, 1.0313, 2.07331);
    //     Eigen::Vector3f target(2.92191, 0.98, 1.55037);
    //     camera.direction = (target - camera.position).normalized();

    // pbr camera
    // std::unique_ptr<Camera> cave_camera = std::make_unique<Camera>(Eigen::Vector3f(0.0f, 80, 300),
    //                                                               Eigen::Vector3f(0.0f, 0.0f, -1.0f));
    // camera.position = Eigen::Vector3f(0.0f, 80, 300);
    // camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    CubeMapEnvironmentPass *env_pass = new CubeMapEnvironmentPass();
    env_pass->attachShader(vernon_base_dir + "shaders/cube_map.vert", vernon_base_dir + "shaders/cube_map.frag");
    vector<std::string> faces{
        vernon_base_dir + "models/cubemap/Skybox/skybox/right.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/left.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/top.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/bottom.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/front.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/back.jpg",
    };
    //    vector<std::string> faces{
    //        "models/cubemap/Skybox/posx.jpg",
    //        "models/cubemap/Skybox/negx.jpg",
    //        "models/cubemap/Skybox/posy.jpg",
    //        "models/cubemap/Skybox/negy.jpg",
    //        "models/cubemap/Skybox/posz.jpg",
    //        "models/cubemap/Skybox/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/Indoor/posx.jpg",
    //        "models/cubemap/Indoor/negx.jpg",
    //        "models/cubemap/Indoor/posy.jpg",
    //        "models/cubemap/Indoor/negy.jpg",
    //        "models/cubemap/Indoor/posz.jpg",
    //        "models/cubemap/Indoor/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/GraceCathedral/posx.jpg",
    //        "models/cubemap/GraceCathedral/negx.jpg",
    //        "models/cubemap/GraceCathedral/posy.jpg",
    //        "models/cubemap/GraceCathedral/negy.jpg",
    //        "models/cubemap/GraceCathedral/posz.jpg",
    //        "models/cubemap/GraceCathedral/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/CornellBox/posx.jpg",
    //        "models/cubemap/CornellBox/negx.jpg",
    //        "models/cubemap/CornellBox/posy.jpg",
    //        "models/cubemap/CornellBox/negy.jpg",
    //        "models/cubemap/CornellBox/posz.jpg",
    //        "models/cubemap/CornellBox/negz.jpg",
    //    };
    env_pass->setCubeMap(faces);

    VernonTimer::sceneStartup();
}

void MainEditorViewer::paintGL() {
    auto begin = std::chrono::steady_clock::now();
    auto begin_ms = chrono::duration_cast<chrono::milliseconds>(begin.time_since_epoch());
    glClearColor(0.8f, 0.8f, 0.8f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    scene->render();
    auto end = std::chrono::steady_clock::now();
    auto end_ms = chrono::duration_cast<chrono::milliseconds>(end.time_since_epoch());
    printf("fps=%f\n", 1000.0 / (end_ms.count() - begin_ms.count()));
    // proxy.render();
}

void MainEditorViewer::paintEvent(QPaintEvent *event) { QOpenGLWidget::paintEvent(event); }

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
    press_pos = event->position();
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
    }
}

void MainEditorViewer::mouseReleaseEvent(QMouseEvent *event) {
    release_pos = event->position();
    if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
        // Rect rect = release_pos - press_pos;
        // scene->getCamera()->selectRegion(rect);
    }
    // scene->strokeTerminate();
    scene->releaseCursor();
    left_drag = false;
    right_drag = false;
    left_right_drag = false;
    update();
}

void MainEditorViewer::mouseMoveEvent(QMouseEvent *event) {
    QPointF cur_pos = event->position();
    QPointF prev_pos = move_pos;
    QPointF screen_offset = cur_pos - prev_pos;
    if (event->buttons() == Qt::LeftButton) {
        if (event->modifiers() == Qt::ControlModifier) {
            scene->updateCursorMove(cur_pos, prev_pos);
            // cout<<"move"<<endl;
        } else if (event->modifiers() == Qt::NoModifier) {
            scene->cursorMoveCatch(cur_pos, prev_pos);
            if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
                scene->getCamera()->moveOnDirection(
                    Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
            }
        }
    } else if (event->buttons() == Qt::RightButton) {
        if (scene->getCamera()->type == PERSPECTIVE_TYPE) {
            scene->getCamera()->rotateView(Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
        } else if (scene->getCamera()->type == ORTHOGRAPHIC_TYPE) {
            scene->getCamera()->moveOnPlane(
                Eigen::Vector2f(screen_offset.x() / width(), -screen_offset.y() / height()));
        }
    }
    move_pos = cur_pos;
    scene->recordCursorPos(event->position());
    update();
}

void MainEditorViewer::keyPressEvent(QKeyEvent *event) {
    int key = event->key();
    // proxy.respondKeyboardOperation(event->modifiers(), key);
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
    } else if (event->modifiers() == Qt::AltModifier) {
        switch (key) {
        case Qt::Key_1:
            scene->setActiveCamera("Default Viewer");
            break;
        case Qt::Key_2:
            scene->setActiveCamera("Front Viewer");
            break;
        case Qt::Key_3:
            scene->setActiveCamera("Back Viewer");
            break;
        case Qt::Key_4:
            scene->setActiveCamera("Left Viewer");
            break;
        case Qt::Key_5:
            scene->setActiveCamera("Right Viewer");
            break;
        case Qt::Key_6:
            scene->setActiveCamera("Top Viewer");
            break;
        case Qt::Key_7:
            scene->setActiveCamera("Bottom Viewer");
            break;
        default:
            std::cout << "unsupported alt cmd" << endl;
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
    case Qt::Key_B: {
        /*context()->moveToThread(render_thread);
        connect(this, SIGNAL(aboutToCompose()), render_thread, SLOT(stopExecute()));
        connect(this, SIGNAL(frameSwapped()), render_thread, SLOT(continueExecute()));

        render_thread->start();*/
        timer->start(30);
        break;
    }
    case Qt::Key_N: {
        timer->stop();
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

MainEditorViewer::~MainEditorViewer() {
    delete timer;
    delete render_thread;
}
