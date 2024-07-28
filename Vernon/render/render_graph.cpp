#include "render_graph.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

RenderGraph::RenderGraph() {}

void RenderGraph::setFixedThreadNumber(int thread_num) {}

void RenderGraph::finalize() { render_sequence = render_graph.topologicalSort(); }

void RenderGraph::addDependency(const std::shared_ptr<RenderPass> &depender,
                                const std::shared_ptr<RenderPass> &dependee) {
    render_graph.addEdge(depender->handle(), dependee->handle());
    finalize();
}

void RenderGraph::clear() {
    render_sequence.clear();
    name_to_handle.clear();
    render_pass_map.clear();
    used_handles.clear();
    render_graph.clear();
}

void RenderGraph::render(Scene *scene) {
    for (auto &pass_handle : render_sequence) {
        render_pass_map[pass_handle]->prolog();
        render_pass_map[pass_handle]->render(scene);
        render_pass_map[pass_handle]->epilog();
    }
}

void RenderGraph::update() {
    for (auto &pass_handle : render_sequence) {
        render_pass_map[pass_handle]->update();
    }
}

RenderGraph::~RenderGraph() { clear(); }

} // namespace Render
} // namespace Vernon
