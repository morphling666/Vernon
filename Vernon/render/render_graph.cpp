#include "render_graph.h"
#include "logger/logger.h"

namespace Vernon {
namespace Render {

RenderGraph::RenderGraph() {}

void RenderGraph::finalize() { render_sequence = render_graph.topologicalSort(); }

void RenderGraph::addDependency(const RenderPass *depender, const RenderPass *dependee) {
    render_graph.addEdge(const_cast<RenderPass *>(depender), const_cast<RenderPass *>(dependee));
    finalize();
}

void RenderGraph::removePass(const RenderPass *pass) {
    RenderPass *nonconst_pass = const_cast<RenderPass *>(pass);
    if (pass_offset.count(nonconst_pass)) {
        size_t offset = pass_offset[nonconst_pass];
        if (offset != render_passes.size() - 1) {
            RenderPass *last_pass = render_passes.back().get();
            std::swap(render_passes[offset], render_passes.back());
            pass_offset[last_pass] = offset;
        }
        render_passes.pop_back();
        pass_offset.erase(nonconst_pass);
        finalize();
    }
}

void RenderGraph::clear() {
    render_sequence.clear();
    render_passes.clear();
    pass_offset.clear();
    render_graph.clear();
}

void RenderGraph::render(Scene *scene) {
    for (auto &pass : render_sequence) {
        pass->prolog();
        pass->render(scene);
        pass->epilog();
    }
}

void RenderGraph::update() {
    for (auto &pass : render_sequence) {
        pass->update();
    }
}

RenderGraph::~RenderGraph() { clear(); }

} // namespace Render
} // namespace Vernon
