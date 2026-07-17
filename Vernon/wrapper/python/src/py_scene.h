#ifndef VERNON_PYTHON_SCENE_H
#define VERNON_PYTHON_SCENE_H

#include "py_camera.h"
#include "py_gui.h"
#include "py_landscape.h"
#include "py_object.h"
#include "render/render_system.h"
#include "scene/scene.h"

namespace vernon {
namespace render {
class CubeMapEnvironmentPass;
class ShadowMapPass;
class ForwardPass;
class PlanetRenderer;
class PlanetRenderPass;
} // namespace render

class PyScene {
public:
    PyScene(std::string name, PyGUI *py_gui);
    ~PyScene();
    void addObject(PyObject *obj);
    void addCamera(PyCamera *camera);
    void addTerrain(PyPlanet *planet);
    void updateAnchor(f64 lat, f64 lon, f64 alt);
    void render();

private:
    void setupScene();
    void setupUI(GUI &gui);
    Scene scene_;
    render::CubeMapEnvironmentPass *cubemap_pass_{nullptr};
    render::ShadowMapPass *shadow_pass_{nullptr};
    render::ForwardPass *shading_pass_{nullptr};
    render::PlanetRenderPass *planet_pass_{nullptr};
    std::unique_ptr<render::PlanetRenderer> renderer_;
    render::RenderSystem render_sys_;
};

} // namespace vernon

#endif