#include "render_graph.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

void registerRenderPasses() {
    RenderPassCreator<CascadedShadowMapPass, const std::string_view &, int, int, int> shadowmap_creator;
    RenderPassCreator<GBufferPass, const std::string_view &, int, int, GLuint> gbuffer_creator0;
    RenderPassCreator<GBufferPass, const std::string_view &, GLuint> gbuffer_creator1;
    RenderPassCreator<ForwardRenderPass, const std::string_view &> forwardrender_creator;
    RenderPassCreator<EnvironmentPass, const std::string_view &> default_env_creator;
    RenderPassCreator<CubeMapEnvironmentPass, const std::string_view &, const std::vector<std::string> &>
        cubemap_creator;
    RenderPassCreator<CustomedRenderPass, const std::string_view &> customed_creator;
    RenderPassCreator<MeshRenderPass, Geometry::PolygonMesh *, int> mesh_creator0;
    RenderPassCreator<MeshRenderPass, const std::string_view &, Geometry::PolygonMesh *, int> mesh_creator1;
}

RenderGraph::RenderGraph() {}

void RenderGraph::setFixedThreadNumber(int thread_num) {}

void RenderGraph::finalize() {
    // render_sequence = render_graph.topologicalSort();
}

void RenderGraph::clear() {
    for (auto it = render_pass_map.begin(); it != render_pass_map.end(); ++it) {
        delete (it->second);
    }
    render_pass_map.clear();
}

void RenderGraph::render(Scene *scene) {
    for (auto &pass_name : render_sequence) {
        render_pass_map[pass_name]->render(scene);
    }
}

RenderGraph::~RenderGraph() { clear(); }

} // namespace Render
} // namespace Vernon
