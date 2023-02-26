#include "main_editor_proxy.h"

namespace Vernon {

MainEditorProxy::MainEditorProxy(QOpenGLWidget *w) : window(w), cur_state(NormalEditMode) {
    scene.reset(new Scene(width(), height()));
    scene->setCurrentWindow(w);

    transition<const VernonVector2 &>(NormalEditMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MousePress),
                                      ObjectSelectMode,
                                      [this](const VernonVector2 &screen_pos) -> bool {
                                          std::cout << "mouse left press=" << screen_pos << std::endl;
                                          selected_objs.clear();
                                          int obj_id = 1; // scene->hitObject(screen_pos);
                                          if (obj_id == -1)
                                              return false;
                                          selected_objs.insert(obj_id);

                                          return true;
                                      })
        .transition<const VernonVector2 &>(
            NormalEditMode, VernonMouseEvent(Qt::ShiftModifier, Qt::LeftButton, MousePress), ObjectSelectMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                int obj_id = -1; // scene->hitObject(screen_pos);
                if (obj_id == -1)
                    return false;
                selected_objs.insert(obj_id);
                return true;
            })
        .transition<const VernonVector2 &>(NormalEditMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           NormalEditMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "normal mouse move=" << screen_pos << std::endl;
                                               return true;
                                           })
        .transition<const VernonVector2 &>(
            ObjectSelectMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseRelease), ObjectSelectMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                std::cout << "sel mouse release=" << screen_pos << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(
            ObjectSelectMode, VernonMouseEvent(Qt::NoModifier, Qt::LeftButton, MouseRelease), ObjectSelectMode,
            [this](const VernonVector2 &screen_pos) -> bool {
                std::cout << "sel mouse left release=" << screen_pos << std::endl;
                return true;
            })
        .transition<const VernonVector2 &>(ObjectSelectMode, VernonMouseEvent(Qt::NoModifier, Qt::NoButton, MouseMove),
                                           ObjectSelectMode,
                                           [this](const VernonVector2 &screen_pos) -> bool {
                                               std::cout << "sel mouse move=" << screen_pos << std::endl;
                                               return true;
                                           })
        .transition<const std::string &>(NormalEditMode, VernonCommandEvent(0), NormalEditMode,
                                         [this](const std::string &filename) -> bool {
                                             scene->loadObject(filename);
                                             return true;
                                         });
    //        .transition<int>(NormalEditMode, VernonCommandEvent(1),
    //                                               NormalEditMode, [this](int mode) -> bool {
    //                                                    scene->setRenderMode(mode);
    //                                                    return true;
    //                                        })
    //        .transition<const std::string &, objectType>(NormalEditMode, VernonCommandEvent(2),
    //                                               NormalEditMode, [this](const std::string &filename, objectType
    //                                               type) -> bool {
    //                                                    scene->loadObject(filename, type);
    //                                                    return true;
    //                                        })
    //        .transition<const std::string &>(NormalEditMode, VernonCommandEvent(3),
    //                                               NormalEditMode, [this](const std::string &filename) -> bool {
    //                                                     GLTF gltf;
    //                                                     gltf.loadGLTF(filename);
    //                                                     gltf.addToScene(scene.get());
    //                                                    return true;
    //                                        });
}

void MainEditorProxy::setProxy(QOpenGLWidget *w) {
    window = w;
    scene.reset(new Scene(width(), height()));
    scene->setCurrentWindow(w);
}

void MainEditorProxy::initScene() {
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

    VernonTimer::sceneStartup();
}

void MainEditorProxy::render() {
    auto begin = std::chrono::steady_clock::now();
    auto begin_ms = chrono::duration_cast<chrono::milliseconds>(begin.time_since_epoch());
    glClearColor(0.8f, 0.8f, 0.8f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    scene->render();
    if (active_stroke)
        active_stroke->strokeDisplay();
    auto end = std::chrono::steady_clock::now();
    auto end_ms = chrono::duration_cast<chrono::milliseconds>(end.time_since_epoch());
    printf("fps=%f\n", 1000.0 / (end_ms.count() - begin_ms.count()));
}

// FSM
/*        leftclick + mouseMove
 * normal ----------------------> cameraMoveOnDir, normal
 *        rightclick + mouseMove
 * normal ----------------------> cameraRotateOnFocus, normal
 *        ctrl + mouseMove
 * normal ----------------------> cameraRotateOnPosition, normal
 *        A, S, D, W, Q, E
 * normal ----------------------> cameraMoveOnPlane, normal
 *        leftclick
 * normal ----------------------> addHitObject , if hit select_mode else normal
 *        shift + leftclick
 * normal ----------------------> addHitObject , if hit select_mode else normal
 *        clickStroke
 * normal ----------------------> strokeSet, if not select stroke, stroke_mode else normal
 *               leftclick
 * select_mode ----------------------> checkHitObject , if hit select_mode else normal
 *              shift + leftclick
 * select_mode ----------------------> addHitObject , if hit select_mode else normal
 *               R,T,F
 * select_mode ----------------------> objectTransform , select_mode
 *             mouseMove
 * stroke_mode ----------------------> checkHitAndDispalyRegion, stroke_mode
 *              clickStroke
 * stroke_mode ----------------------> strokeSet, if not select stroke, stroke_mode else normal
 *
 *
 *
 *
 */

void MainEditorProxy::cursorMoveHandle(VernonVector2 &screen_move) {}

void MainEditorProxy::activeStroke(StrokeType type) {
    switch (type) {
    case VIEW_STROKE:
        active_stroke.reset();
        break;
    case ENGRAVE_STROKE:
        active_stroke.reset(new EngraveStroke(scene.get()));
        break;
    case SHADING_STROKE:
        active_stroke.reset(new ShadingStroke(scene.get(), vernon_base_dir + "texture/black_red_checker.jpg"));
        break;
    case CREASE_STROKE:
        active_stroke.reset(new CreaseStroke(scene.get()));
        break;
    case RELIEF_STROKE:
        active_stroke.reset(new ReliefStroke(scene.get()));
        break;
    case EXTRUSION_STROKE:
        active_stroke.reset(new ExtrusionStroke(scene.get()));
        break;
    case MOVE_STROKE:
        active_stroke.reset(new MoveStroke(scene.get()));
        break;
    default:
        VERNON_LOG(WARNING) << "unknown stroke type" << endl;
        break;
    }
}

void MainEditorProxy::rollBack() {}

MainEditorProxy::~MainEditorProxy() {}

} // namespace Vernon
