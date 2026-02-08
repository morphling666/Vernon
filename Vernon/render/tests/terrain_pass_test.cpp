#include "procedual_generator/landscape.h"
#include "render/camera.h"
#include "render/pass/terrain_pass.h"
#include "render/render_system.h"
#include "scene/scene.h"
#include "tests/common.h"
using namespace vernon;
using namespace vernon::render;

class TerrainPassTest : public vernon::AppTestEnvironment {};

TEST_F(TerrainPassTest, Planet) {
    Scene scene;
    GlobalPosition anchor{0, 0, 100};
    PerspCameraParam param;
    auto camera = std::make_shared<PerspectiveCamera>(param);
    scene.addCamera(camera);
    auto *render_system = test_app.addSystem<RenderSystem>(&scene);
    constexpr f64 earth_radius = 6371000;
    Planet planet(earth_radius);
    planet.generateChunk(anchor);
    auto *pass = render_system->buildRenderPass<PlanetRenderPass>(scene.renderContext(), &planet);
    pass->update(anchor);
    test_app.run();
}