#include "render_graph.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

RenderGraph::RenderGraph() {}

void RenderGraph::setFixedThreadNumber(int thread_num) {}

void RenderGraph::finalize() { render_sequence = render_graph.topologicalSort(); }

void RenderGraph::addDependency(RenderPassHandle depender, RenderPassHandle dependee) {
    render_graph.addEdge(depender, dependee);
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
        render_pass_map[pass_handle]->render(scene);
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
