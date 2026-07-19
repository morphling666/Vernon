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
#include "scene/planet_actor.h"
#include "scene/scene.h"
#include "tests/common.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

using namespace vernon;
using namespace vernon::render;

class TerrainPassTest : public vernon::AppTestEnvironment {
public:
    TerrainPassTest() : AppTestEnvironment(545, 963) {}
};

/// One offline replay snapshot of the vision pipeline state — exactly the
/// schema vision.py's save_debug_packet writes to
/// `frontend/python/examples/robot/vision_debug/packet_<timestamp>.json`.
/// `rotation` is OpenCV camera->world (matches the live wire format in
/// Server::upload's _ARTRACKER_FMT). `translation` is the camera origin in
/// ENU meters relative to the anchor. Fields not used by this test (image
/// path, timestamp) are intentionally ignored — keeping the struct small
/// and the loader tolerant of additional fields the JSON may carry.
struct ReplayPacket {
    f32 fx{0.0F};
    f32 fy{0.0F};
    f32 cx{0.0F};
    f32 cy{0.0F};
    Eigen::Matrix3f rotation_cv{Eigen::Matrix3f::Identity()};
    Eigen::Vector3f translation{Eigen::Vector3f::Zero()};
    f64 latitude{0.0};
    f64 longitude{0.0};
    f64 altitude{0.0};
};

inline ReplayPacket loadReplayPacket(const std::filesystem::path &path) {
    std::ifstream stream(path);
    if (!stream) {
        throw std::runtime_error("loadReplayPacket: cannot open " + path.string());
    }
    nlohmann::json root;
    stream >> root;

    ReplayPacket pkt;
    pkt.fx = root.at("fx").get<f32>();
    pkt.fy = root.at("fy").get<f32>();
    pkt.cx = root.at("cx").get<f32>();
    pkt.cy = root.at("cy").get<f32>();
    const auto &rotation = root.at("rotation");
    for (i32 row = 0; row < 3; ++row) {
        for (i32 col = 0; col < 3; ++col) {
            pkt.rotation_cv(row, col) = rotation.at(row).at(col).get<f32>();
        }
    }
    const auto &translation = root.at("translation");
    for (i32 i = 0; i < 3; ++i) {
        pkt.translation(i) = translation.at(i).get<f32>();
    }
    pkt.latitude = root.at("latitude").get<f64>();
    pkt.longitude = root.at("longitude").get<f64>();
    pkt.altitude = root.at("altitude").get<f64>();
    return pkt;
}

/// Resolve the packet path the test should consume. Env var override
/// (`VERNON_REPLAY_PACKET`) wins; otherwise default to a known capture
/// the user has already produced so the test runs out of the box.
inline std::filesystem::path resolveReplayPacketPath() {
    if (const char *env_path = std::getenv("VERNON_REPLAY_PACKET"); env_path != nullptr) {
        return std::filesystem::path(env_path);
    }
    return std::filesystem::path(vernon_base_dir) / "frontend/python/examples/robot/vision_debug/"
                                                    "packet_1779785138418.json";
}

inline f32 envFloat(const char *name, f32 fallback) {
    if (const char *raw = std::getenv(name); raw != nullptr && raw[0] != '\0') {
        return static_cast<f32>(std::atof(raw));
    }
    return fallback;
}

inline bool envFlag(const char *name, bool fallback = false) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0') {
        return fallback;
    }
    return raw[0] == '1' || raw[0] == 't' || raw[0] == 'T' || raw[0] == 'y' || raw[0] == 'Y';
}

inline Eigen::Matrix3f replayCameraRotation(const ReplayPacket &pkt) {
    Eigen::Matrix3f rotation;
    rotation.col(0) = pkt.rotation_cv.col(0);  // Vernon local +X = camera right
    rotation.col(1) = -pkt.rotation_cv.col(1); // Vernon local +Y = camera up
    rotation.col(2) = -pkt.rotation_cv.col(2); // Vernon local +Z = camera backward
    return rotation;
}

// class CameraSystem : public SystemBase {
// public:
//     CameraSystem(PlanetRenderPass *pass, Planet *planet, PerspectiveCamera *camera)
//         : camera_(camera), planet_(planet), pass_(pass) {
//         // tick_interval = 1s;
//         planet_->generateChunk(anchor_);
//     }
//     const GlobalPosition &anchor() const { return anchor_; }
//     void fixedUpdate() override {
//         camera_->translateInRefFrame(Eigen::Vector3f(0.1, 0.1, 0), utils::Frame3f());
//         pass_->update(anchor_);
//     }

// private:
//     PerspectiveCamera *camera_;
//     Planet *planet_;
//     PlanetRenderPass *pass_;
//     GlobalPosition anchor_{31, 121, 10};
//     // GlobalPosition anchor_{80, 121, 10};
// };

// TEST_F(TerrainPassTest, Planet) {
//     // setup render system
//     Scene scene;
//     PerspCameraParam param;
//     param.eye = Eigen::Vector3f(0, 0, 10);
//     param.focus = Eigen::Vector3f(30, 30, 0);
//     // param.focus = Eigen::Vector3f(10, 0, 10);
//     auto camera = std::make_shared<PerspectiveCamera>(param, Eigen::Vector3f(0, 0, 1));
//     scene.addCamera(camera);
//     auto *render_system = test_app.addSystem<RenderSystem>(&scene);
//     // setup planet
//     constexpr f64 earth_radius = 6371000;
//     Planet planet(earth_radius);

//     PlanetRenderer renderer(&planet);
//     auto *pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &renderer);

//     auto *camera_system = test_app.addSystem<CameraSystem>(pass, &planet, camera.get());
//     test_app.addDependency(camera_system, render_system);
//     // pass->update(anchor);
//     // display
//     GUI *gui = test_app.getGUI();
//     auto *dock = gui->buildDockSpace();
//     auto *window = gui->buildElement<Window>("Planet Viewer");
//     dock->dockWindow(window->name());
//     window->hideTabBar() = true;
//     // handle resize
//     window->subscribe<ResizeEvent>([gui, camera_system, pass, &scene](const ResizeEvent &event) {
//         float width = event.new_size.x();
//         float height = event.new_size.y();
//         auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene.getActiveCamera());
//         camera->setPerspective(M_PI / 4, width, height, camera->zNear(), camera->zFar());
//         Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui->dpi());
//         scene.resize(resolution.x(), resolution.y());
//         pass->update(camera_system->anchor());
//     });

//     window->visual().addVisualCallback([gui, &scene](const Painter &painter) {
//         Rectangle rect;
//         rect.uv_min = Eigen::Vector2f(0, 1);
//         rect.uv_max = Eigen::Vector2f(1, 0);
//         painter.fillRectImage(rect, scene.framebuffer().texture(GL_COLOR_ATTACHMENT0));
//         Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
//         painter.fillRectText(text_rect, utils::format("fps: {}", gui->fps()));
//     });
//     auto captured = runAndCapture(test_app, scene.framebuffer(), 1);
//     goldenImageTest(captured, vernon_base_dir + "render/tests/golden/planet.png");
// }

// /// Places a skinned character on the planet surface using anchor-relative transforms.
// /// The double-precision GPS→ECEF subtract happens on CPU; only small float offsets reach the GPU.
// class CharacterOnPlanetSystem : public SystemBase {
// public:
//     CharacterOnPlanetSystem(PlanetRenderPass *planet_pass, Planet *planet, Skeleton *skeleton,
//                             PerspectiveCamera *camera)
//         : planet_pass_(planet_pass), planet_(planet), skeleton_(skeleton), camera_(camera) {
//         planet_->generateChunk(anchor_);
//         planet_pass_->update(anchor_);
//     }

//     const GlobalPosition &anchor() const { return anchor_; }

//     void update() override {
//         // Slowly walk eastward on the sphere
//         anchor_.latitude += 0.0000002;

//         Eigen::Vector3d char_dir = anchor_.gpsToUnit();
//         f64 terrain_h = 0; // planet_->sampleHeight(char_dir);

//         // Anchor-relative character position (double subtract, then cast to float)
//         Eigen::Vector3d anchor_ecef = char_dir * (anchor_.altitude + planet_->radius());
//         Eigen::Vector3d char_ecef = char_dir * (planet_->radius() + terrain_h + 4);
//         Eigen::Matrix3d enu = anchor_.getENUBasis();
//         Eigen::Vector3f char_local = (enu.transpose() * (char_ecef - anchor_ecef)).cast<float>();

//         // Rotate model from Y-up (glTF convention) to Z-up (ENU)
//         Eigen::Matrix3f y_up_to_z_up;
//         y_up_to_z_up << 1, 0, 0, 0, 0, -1, 0, 1, 0;

//         // Apply heading rotation around the ENU up-axis (Z) so the character faces North
//         Eigen::Matrix3f heading = Eigen::AngleAxisf(M_PI, Eigen::Vector3f::UnitZ()).toRotationMatrix();
//         Eigen::Matrix3f char_orient = heading * y_up_to_z_up;

//         // Set root joint transform; frameUpdate() fires automatically via
//         // updateSelfAndSubTreeFrame and publishes Coalesce TransformUpdate.
//         auto *root = skeleton_->getJoint(1);
//         if (root != nullptr) {
//             root->setRelativeFrame(char_local, char_orient);
//             root->setLocalScale(Eigen::Vector3f::Constant(5));
//         }

//         // Place camera behind and above character in ENU frame.
//         // setRelativeFrame → updateSelfAndSubTreeFrame → Camera::frameUpdate()
//         // which updates view matrix, projection, and frustum automatically.
//         Eigen::Vector3f cam_offset(0.f, -20.f, 5.f);
//         Eigen::Vector3f cam_pos = char_local + cam_offset;
//         Eigen::Vector3f cam_focus = char_local + Eigen::Vector3f(0.f, 0.f, 4.f);
//         Eigen::Vector3f dir = (cam_focus - cam_pos).normalized();
//         Eigen::Vector3f u_vec = camera_->initUp().cross(dir).normalized();
//         Eigen::Matrix3f rotation;
//         rotation.col(0) = -u_vec;
//         rotation.col(1) = dir.cross(u_vec).normalized();
//         rotation.col(2) = -dir;
//         camera_->setRelativeFrame(cam_pos, rotation);

//         planet_pass_->update(anchor_);
//     }

// private:
//     PlanetRenderPass *planet_pass_;
//     Planet *planet_;
//     Skeleton *skeleton_;
//     PerspectiveCamera *camera_;
//     GlobalPosition anchor_{31, 121, 10};
// };

// TEST_F(TerrainPassTest, CharacterWalkOnPlanet) {
//     Scene scene;

//     // Camera in ENU frame (Z-up): behind and above origin
//     PerspCameraParam cam_param;
//     cam_param.eye = Eigen::Vector3f(-4, 0, 2);
//     cam_param.focus = Eigen::Vector3f(0, 0, 2);
//     cam_param.z_near = 0.1f;
//     cam_param.z_far = 2000.f;
//     auto camera = std::make_shared<PerspectiveCamera>(cam_param, Eigen::Vector3f(0, 0, 1));
//     scene.addCamera(camera);

//     // Directional sunlight
//     auto sun = std::make_shared<DirectionalLight>(Eigen::Vector3f(0.3f, 0.5f, -1.f), Eigen::Vector3f(8, 8, 8));
//     scene.addLight(sun);

//     auto *render_system = test_app.addSystem<RenderSystem>(&scene);
//     auto *anim_system = test_app.addSystem<SkinAnimationSystem>(&scene);

//     // Planet terrain
//     constexpr f64 earth_radius = 6371000;
//     Planet planet(earth_radius);
//     PlanetRenderer planet_renderer(&planet);
//     auto *planet_pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &planet_renderer);

//     // Character (mesh + skeleton + walk animation)
//     GLTFParser parser(vernon_base_dir + "assets/models/mannequin/mannequin.gltf");
//     GLTFSceneAdaptor adaptor(parser.data());
//     adaptor.addToScene(&scene, anim_system);

//     GLTFParser walk_parser(vernon_base_dir + "assets/models/walk_forward/walk_forward.gltf");
//     GLTFSceneAdaptor walk_adaptor(walk_parser.data());
//     walk_adaptor.addAnimationsToScene(&scene, anim_system);

//     anim_system->setActiveClip("www.characters3d.com | Walk Forward");

//     auto *skeleton = anim_system->getSkeleton(0);
//     ASSERT_NE(skeleton, nullptr);

//     // Forward pass for the character mesh
//     auto *forward_pass =
//         render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());
//     render_system->addDependency(planet_pass, forward_pass);

//     // Character placement system: runs after animation, before rendering
//     auto *char_system = test_app.addSystem<CharacterOnPlanetSystem>(planet_pass, &planet, skeleton, camera.get());
//     test_app.addDependency(anim_system, char_system);
//     test_app.addDependency(char_system, render_system);

//     // GUI
//     setupSceneViewer(test_app, scene, "Character Walk On Planet");

//     test_app.run();
// }

class PlanetSystem : public SystemBase {
public:
    PlanetSystem(PlanetRenderPass *pass, GlobalPosition anchor) : pass_(pass), anchor_(anchor) {}
    const GlobalPosition &anchor() const { return anchor_; }
    void update() override {
        if (flag_) {
            pass_->update(anchor_);
            flag_ = false;
        }
    }

private:
    bool flag_{true};
    PlanetRenderPass *pass_;
    GlobalPosition anchor_;
};

TEST_F(TerrainPassTest, PlanetTerrainGeneration) {
    // Load the captured vision frame (camera intrinsics, extrinsics, GPS
    // anchor) so we can re-run terrain rendering against the same scene
    // the live pipeline saw. Path is overridable via VERNON_REPLAY_PACKET.
    const ReplayPacket pkt = loadReplayPacket(resolveReplayPacketPath());

    Scene scene;

    // Camera in ENU frame (Z-up). Intrinsics → projection, OpenCV
    // rotation → Vernon local axes (X right, Y up, Z back = -CV forward).
    // Near/far stay test-locals — vision.py's packet doesn't carry them.
    PerspCameraParam cam_param;
    cam_param.z_near = 0.1f;
    const bool look_down_camera = envFlag("VERNON_TERRAIN_LOOK_DOWN_CAMERA");
    const f32 debug_height = envFloat("VERNON_TERRAIN_DEBUG_HEIGHT", 600.0F);
    cam_param.z_far = std::max(1000.0F, debug_height + 100.0F);
    cam_param.width = 2.0f * pkt.cx;
    cam_param.height = 2.0f * pkt.cy;
    cam_param.fov = 2.0f * std::atan(cam_param.height / (2.0f * pkt.fy));
    auto camera = std::make_shared<PerspectiveCamera>(cam_param, Eigen::Vector3f(0, 0, 1));

    Eigen::Vector3f camera_pos = pkt.translation;
    Eigen::Matrix3f rotation = replayCameraRotation(pkt);
    if (look_down_camera) {
        // Debug top-down camera: Vernon camera looks along local -Z, so
        // identity rotation in ENU looks straight down from +Z.
        camera_pos = Eigen::Vector3f(0.0F, 0.0F, debug_height);
        rotation = Eigen::Matrix3f::Identity();
    }
    camera->setRelativeFrame(camera_pos, rotation);
    scene.addCamera(camera);

    // Directional sunlight
    auto sun = std::make_shared<DirectionalLight>(Eigen::Vector3f(0.0f, -0.5f, -1.f), Eigen::Vector3f(8, 8, 8));
    scene.addLight(sun);

    // Planet terrain
    constexpr f64 earth_radius = 6371000;
    Planet planet(earth_radius, 17, 8, vernon_base_dir + "applications/robot/terrain_data");
    // PlanetActor::ChunkSelection replay_chunks{
    //     {2, utils::QuadNodeIndex{13, 6618, 7007}},   {2, utils::QuadNodeIndex{16, 52952, 56058}},
    //     {2, utils::QuadNodeIndex{16, 52953, 56058}}, {2, utils::QuadNodeIndex{16, 52952, 56059}},
    //     {2, utils::QuadNodeIndex{16, 52953, 56059}}, {2, utils::QuadNodeIndex{14, 13238, 14015}},
    //     {2, utils::QuadNodeIndex{15, 26474, 28032}}, {2, utils::QuadNodeIndex{15, 26475, 28032}},
    //     {2, utils::QuadNodeIndex{14, 13238, 14016}}, {2, utils::QuadNodeIndex{14, 13239, 14016}},
    // };
    PlanetActor::ChunkSelection replay_chunks{
        {2, utils::QuadNodeIndex{13, 6618, 7006}},   {2, utils::QuadNodeIndex{13, 6618, 7007}},
        {2, utils::QuadNodeIndex{16, 52952, 56058}}, {2, utils::QuadNodeIndex{16, 52953, 56058}},
        {2, utils::QuadNodeIndex{16, 52952, 56059}}, {2, utils::QuadNodeIndex{16, 52953, 56059}},
        {2, utils::QuadNodeIndex{14, 13238, 14015}}};

    PlanetActor actor(&planet, &scene);
    actor.setChunkSelectionOverride(std::move(replay_chunks));
    PlanetRenderer planet_renderer(&actor);

    auto *render_system = test_app.addSystem<RenderSystem>(&scene);

    auto *planet_pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &planet_renderer);
    // Forward pass for the character mesh
    auto *forward_pass =
        render_system->buildRenderPass<ForwardPass>(scene.renderContext(), &render_system->preprocessor());
    render_system->addDependency(planet_pass, forward_pass);

    auto *planet_system =
        test_app.addSystem<PlanetSystem>(planet_pass, GlobalPosition{pkt.latitude, pkt.longitude, pkt.altitude});
    test_app.addDependency(planet_system, render_system);

    // GUI
    // setupSceneViewer(test_app, scene, "Planet Terrain Generation");
    GUI *gui = test_app.getGUI();
    auto *dock = gui->buildDockSpace();
    auto *window = gui->buildElement<Window>("Planet Terrain Generation");
    dock->dockWindow("Planet Terrain Generation");
    window->hideTabBar() = true;
    window->subscribe<ResizeEvent>([gui, &scene](const ResizeEvent &event) {
        float width = event.new_size.x();
        float height = event.new_size.y();
        // auto camera = std::dynamic_pointer_cast<PerspectiveCamera>(scene.getActiveCamera());
        // camera->setPerspective(camera->fov(), width, height, camera->zNear(), camera->zFar());
        Eigen::Vector2f resolution = event.new_size.cwiseProduct(gui->dpi());
        scene.resize(resolution.x(), resolution.y());
    });
    window->visual().addVisualCallback([gui, &scene](const Painter &painter) {
        Rectangle rect;
        rect.uv_min = Eigen::Vector2f(0, 1);
        rect.uv_max = Eigen::Vector2f(1, 0);
        painter.fillRectImage(rect, scene.framebuffer().texture(GL_COLOR_ATTACHMENT0));
        Rectangle text_rect(Eigen::Vector2f(90_pct, 2_pct), Eigen::Vector2f(100_pct, 8_pct));
        painter.fillRectText(text_rect, utils::format("fps: {}", gui->fps()));
    });
    // auto captured = runAndCapture(test_app, scene.framebuffer(), 1);
    // goldenImageTest(captured, vernon_base_dir + "render/tests/golden/planet_terrain_generation.png");
    test_app.run();
}