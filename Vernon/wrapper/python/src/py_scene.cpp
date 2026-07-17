#include "py_scene.h"
#include "render/camera.h"
#include "render/pass/csm.h"
#include "render/pass/forward_shading.h"
#include "render/pass/terrain_pass.h"

namespace vernon {
PyScene::PyScene(std::string name, PyGUI *py_gui) : scene_(std::move(name)), render_sys_(&scene_) {
    setupScene();
    setupUI(py_gui->getGUI());
}

PyScene::~PyScene() = default;

void PyScene::addObject(PyObject *obj) { scene_.addObject(obj->getObject()); }

void PyScene::addCamera(PyCamera *camera) {
    // default actiavte in python scene
    CameraId id = scene_.addCamera(camera->getCamera());
    scene_.activeCameraById(id);
}

void PyScene::addTerrain(PyPlanet *planet) {
    // renderer_ = std::make_unique<render::PlanetRenderer>(&planet->getPlanet());
    // planet_pass_ = render_sys_.buildRenderPass<render::PlanetRenderPass>(scene_.renderContext(), renderer_.get());

    // render_sys_.addDependency(shading_pass_, planet_pass_);
}

void PyScene::updateAnchor(f64 lat, f64 lon, f64 alt) { planet_pass_->update(GlobalPosition{lat, lon, alt}); }

void PyScene::render() { render_sys_.update(); }

void PyScene::setupScene() {
    scene_.initScene();

    std::shared_ptr<DirectionalLight> sun_light =
        std::make_shared<DirectionalLight>(Eigen::Vector3f(0, 1, -1), Eigen::Vector3f(0.5, 0.5, 0.5));
    scene_.addLight(sun_light);

    float z_near = 0.1f;
    float z_far = 1000.0f;
    // default camera
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0.0f, -2.0f, 0.0f);
    param.focus = Eigen::Vector3f(0, 0, 0);
    param.width = scene_.width();
    param.height = scene_.height();
    param.z_near = z_near;
    param.z_far = z_far;
    auto default_camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
    CameraId id = scene_.addCamera(default_camera);
    scene_.activeCameraById(id);
    // setup render pass
    // std::array<std::string, 6> faces{
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/posx.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/negx.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/posy.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/negy.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/posz.jpg",
    //     vernon::vernon_base_dir + "models/cubemap/Skybox/negz.jpg",
    // };
    std::array<std::string, 6> faces{
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/right.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/left.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/top.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/bottom.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/front.jpg",
        vernon_base_dir + "assets/models/cubemap/Skybox/skybox/back.jpg",
    };

    render::MeshPreProcessor &prep = render_sys_.preprocessor();
    // cubemap
    cubemap_pass_ = render_sys_.buildRenderPass<render::CubeMapEnvironmentPass>(scene_.renderContext(), faces);
    shadow_pass_ =
        render_sys_.buildRenderPass<render::ShadowMapPass>(scene_.renderContext(), sun_light.get(), &prep, 2048, 2048);
    shading_pass_ = render_sys_.buildRenderPass<render::ForwardPass>(
        scene_.renderContext(), &prep, shadow_pass_->lightVPPort(), shadow_pass_->shadowMapPort());

    cubemap_pass_->prolog = [this]() {
        // after shadow pass, bind default framebuffer for cubemap pass and shading pass
        const render::FrameBuffer &framebuffer = scene_.framebuffer();
        VernonOpenGLBackend.glViewport(0, 0, framebuffer.width(), framebuffer.height());
        framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };
    // shadow_pass->epilog = [this]() {
    //     // after shadow pass, bind default framebuffer for cubemap pass and shading pass
    //     const render::FrameBuffer &framebuffer = scene_.framebuffer();
    //     VernonOpenGLBackend.glViewport(0, 0, framebuffer.width(), framebuffer.height());
    //     framebuffer.bind();
    //     VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // };
    render_sys_.addDependency(shadow_pass_, cubemap_pass_);
    render_sys_.addDependency(cubemap_pass_, shading_pass_);
    // render_sys_.addDependency(shadow_pass, shading_pass);
}

void PyScene::setupUI(GUI &gui) {
    Window *window = gui.buildElement<Window>("Visualizer");
    window->hideTabBar() = true;
    // setup window handler
    window->addMouseEventHandler([this](const MouseEvent &event) { std::cout << "mouse event" << std::endl; });
    window->addKeyboardEventHandler([this](const KeyboardEvent &event) { std::cout << "keyboard event" << std::endl; });
    window->addWheelEventHandler([this](const WheelEvent &event) { std::cout << "wheel event" << std::endl; });

    window->subscribe<ResizeEvent>([this, &gui](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene_.getActiveCamera());
        camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui.dpi());
        scene_.resize(resolution.x(), resolution.y());
        // gbuffer_pass->resize(resolution.x(), resolution.y());
        // ao_pass->resize(resolution.x(), resolution.y());
    });
    VisualEffect &win_visual = window->visual();

    // display framebuffer texture
    win_visual.addVisualCallback([this, &gui](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene_.framebuffer().texture(GL_COLOR_ATTACHMENT0));
        // painter.fillRectImage(rect, ao_pass->ssaoTexture());
        // painter.fillRectImage(rect, ao_pass->ssaoBlurTexture());
        // painter.fillRectImage(rect, gbuffer_pass->normalTexture());
        // painter.fillRectImage(rect, gbuffer_pass->positionTexture());
        // painter.fillRectImage(rect, gbuffer_pass->visibilityTexture());
        // painter.fillRectImage(rect, gbuffer_pass->depthTexture());
        // painter.fillRectImage(rect, gbuffer_pass->albedoTexture());
        // painter.fillRectImage(rect, bloom_pass->bloomTexture());
        // painter.fillRectImage(rect, scene_system->shadow_pass->getShadowTexture(0));
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui.fps()));
    });
}

} // namespace vernon