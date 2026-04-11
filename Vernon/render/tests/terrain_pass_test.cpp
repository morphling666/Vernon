#include "animation/skin_animation_system.h"
#include "arch/ui_system/style_sheet.h"
#include "arch/ui_system/window.h"
#include "env.h"
#include "procedual_generator/landscape.h"
#include "render/camera.h"
#include "render/light/light.h"
#include "render/pass/forward_shading.h"
#include "render/pass/terrain_pass.h"
#include "render/render_system.h"
#include "scene/gltf_adaptor.h"
#include "scene/scene.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::render;

class TerrainPassTest : public vernon::AppTestEnvironment {};

class CameraSystem : public SystemBase {
public:
    CameraSystem(PlanetRenderPass *pass, Planet *planet, PerspectiveCamera *camera)
        : camera_(camera), planet_(planet), pass_(pass) {
        // tick_interval = 1s;
        planet_->generateChunk(anchor_);
    }
    const GlobalPosition &anchor() const { return anchor_; }
    void fixedUpdate() override {
        camera_->translateInRefFrame(Eigen::Vector3f(0.1, 0.1, 0), utils::Frame3f());
        pass_->update(anchor_);
    }

private:
    PerspectiveCamera *camera_;
    Planet *planet_;
    PlanetRenderPass *pass_;
    GlobalPosition anchor_{31, 121, 10};
    // GlobalPosition anchor_{80, 121, 10};
};

TEST_F(TerrainPassTest, Planet) {
    // setup render system
    Scene scene;
    PerspCameraParam param;
    param.eye = Eigen::Vector3f(0, 0, 10);
    param.focus = Eigen::Vector3f(30, 30, 0);
    // param.focus = Eigen::Vector3f(10, 0, 10);
    auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
    scene.addCamera(camera);
    auto *render_system = test_app.addSystem<RenderSystem>(&scene);
    // setup planet
    constexpr f64 earth_radius = 6371000;
    Planet planet(earth_radius);

    PlanetRenderer renderer(&planet);
    auto *pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &renderer);

    auto *camera_system = test_app.addSystem<CameraSystem>(pass, &planet, camera.get());
    test_app.addDependency(camera_system, render_system);
    // pass->update(anchor);
    // display
    GUI *gui = test_app.getGUI();
    auto *dock = gui->buildDockSpace();
    auto *window = gui->buildElement<Window>("Planet Viewer");
    dock->dockWindow(window->name());
    window->hideTabBar() = true;
    // handle resize
    window->subscribe<ResizeEvent>([gui, camera_system, pass, &scene](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene.getActiveCamera());
        camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui->dpi());
        scene.resize(resolution.x(), resolution.y());
        pass->update(camera_system->anchor());
    });

    window->visual().addVisualCallback([gui, &scene](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene.framebuffer().texture(GL_COLOR_ATTACHMENT0));
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui->fps()));
    });
    auto captured = runAndCapture(test_app, scene.framebuffer(), 1);
    goldenImageTest(captured, vernon_base_dir + "render/tests/golden/planet.png");
}

/// Places a skinned character on the planet surface using anchor-relative transforms.
/// The double-precision GPS→ECEF subtract happens on CPU; only small float offsets reach the GPU.
class CharacterOnPlanetSystem : public SystemBase {
public:
    CharacterOnPlanetSystem(PlanetRenderPass *planet_pass, Planet *planet, Skeleton *skeleton,
                            PerspectiveCamera *camera)
        : planet_pass_(planet_pass), planet_(planet), skeleton_(skeleton), camera_(camera) {
        planet_->generateChunk(anchor_);
        planet_pass_->update(anchor_);

        auto *root = skeleton_->getJoint(1);
    }

    const GlobalPosition &anchor() const { return anchor_; }

    void update() override {
        // Slowly walk eastward on the sphere
        // anchor_.longitude += 0.0000002;
        anchor_.latitude += 0.0000002;

        Eigen::Vector3d char_dir = anchor_.gpsToUnit();
        f64 terrain_h = 0; // planet_->sampleHeight(char_dir);

        // Anchor-relative character position (double subtract, then cast to float)
        Eigen::Vector3d anchor_ecef = char_dir * (anchor_.altitude + planet_->radius());
        Eigen::Vector3d char_ecef = char_dir * (planet_->radius() + terrain_h + 4);
        Eigen::Matrix3d enu = anchor_.getENUBasis();
        Eigen::Vector3f char_local = (enu.transpose() * (char_ecef - anchor_ecef)).cast<float>();

        // Rotate model from Y-up (glTF convention) to Z-up (ENU)
        Eigen::Matrix3f y_up_to_z_up;
        y_up_to_z_up << 1, 0, 0, 0, 0, -1, 0, 1, 0;

        // Apply heading rotation around the ENU up-axis (Z) so the character faces North
        Eigen::Matrix3f heading = Eigen::AngleAxisf(M_PI, Eigen::Vector3f::UnitZ()).toRotationMatrix();
        Eigen::Matrix3f char_orient = heading * y_up_to_z_up;

        // Set root joint transform; frameUpdate() fires automatically via
        // updateSelfAndSubTreeFrame and publishes Coalesce TransformUpdate.
        auto *root = skeleton_->getJoint(1);
        if (root != nullptr) {
            root->setRelativeFrame(char_local, char_orient);
            root->setLocalScale(Eigen::Vector3f::Constant(5));
        }

        // Place camera behind and above character in ENU frame.
        // setRelativeFrame → updateSelfAndSubTreeFrame → Camera::frameUpdate()
        // which updates view matrix, projection, and frustum automatically.
        Eigen::Vector3f cam_offset(0.f, -20.f, 5.f);
        Eigen::Vector3f cam_pos = char_local + cam_offset;
        Eigen::Vector3f cam_focus = char_local + Eigen::Vector3f(0.f, 0.f, 4.f);
        Eigen::Vector3f dir = (cam_focus - cam_pos).normalized();
        Eigen::Vector3f u_vec = camera_->initUp().cross(dir).normalized();
        Eigen::Matrix3f rotation;
        rotation.col(0) = -u_vec;
        rotation.col(1) = dir.cross(u_vec).normalized();
        rotation.col(2) = -dir;
        camera_->setRelativeFrame(cam_pos, rotation);

        planet_pass_->update(anchor_);
    }

private:
    PlanetRenderPass *planet_pass_;
    Planet *planet_;
    Skeleton *skeleton_;
    PerspectiveCamera *camera_;
    GlobalPosition anchor_{31, 121, 10};
    GlobalPosition init_anchor_{31, 121, 10};
};

TEST_F(TerrainPassTest, CharacterWalkOnPlanet) {
    Scene scene;

    // Camera in ENU frame (Z-up): behind and above origin
    PerspCameraParam cam_param;
    cam_param.eye = Eigen::Vector3f(-4, 0, 2);
    cam_param.focus = Eigen::Vector3f(0, 0, 2);
    cam_param.z_near = 0.1f;
    cam_param.z_far = 2000.f;
    auto camera = std::make_shared<PerspectiveCamera>(cam_param, Eigen::Vector3f(0, 0, 1));
    scene.addCamera(camera);

    // Directional sunlight
    auto sun = std::make_shared<DirectionalLight>(Eigen::Vector3f(0.3f, 0.5f, -1.f), Eigen::Vector3f(8, 8, 8));
    scene.addLight(sun);

    auto *render_system = test_app.addSystem<RenderSystem>(&scene);
    auto *anim_system = test_app.addSystem<SkinAnimationSystem>(&scene);

    // Planet terrain
    constexpr f64 earth_radius = 6371000;
    Planet planet(earth_radius);
    PlanetRenderer planet_renderer(&planet);
    auto *planet_pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &planet_renderer);

    // Character (mesh + skeleton + walk animation)
    GLTFParser parser(vernon_base_dir + "assets/models/mannequin/mannequin.gltf");
    GLTFSceneAdaptor adaptor(parser.data());
    adaptor.addToScene(&scene, anim_system);

    GLTFParser walk_parser(vernon_base_dir + "assets/models/walk_forward/walk_forward.gltf");
    GLTFSceneAdaptor walk_adaptor(walk_parser.data());
    walk_adaptor.addAnimationsToScene(&scene, anim_system);

    anim_system->setActiveClip("www.characters3d.com | Walk Forward");

    auto *skeleton = anim_system->getSkeleton(0);
    ASSERT_NE(skeleton, nullptr);

    // Forward pass for the character mesh
    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());
    render_system->addDependency(planet_pass, forward_pass);

    // Character placement system: runs after animation, before rendering
    auto *char_system = test_app.addSystem<CharacterOnPlanetSystem>(planet_pass, &planet, skeleton, camera.get());
    test_app.addDependency(anim_system, char_system);
    test_app.addDependency(char_system, render_system);

    // GUI
    setupSceneViewer(test_app, scene, "Character Walk On Planet");

    test_app.run();
}