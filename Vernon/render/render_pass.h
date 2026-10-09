#ifndef RENDER_H
#define RENDER_H

#include "executable_node.h"

#include <functional>
#include <string>

namespace vernon {

class Scene;
class Camera;

namespace render {

/// Legacy render-shaped ExecutableNode. Prefer execute() on new nodes; keep
/// overriding render() until a pass is migrated off Engine GL.
class RenderPass : public ExecutableNode {
public:
    template <typename... InputT>
    RenderPass(std::string name, const InputT &...inputs) : ExecutableNode(std::move(name), inputs...) {}

    static void renderQuad();
    virtual void update() {}
    virtual void render();
    void execute() override { render(); }

    /// Compat aliases for before/after (existing editor / python wiring).
    std::function<void()> &prolog{before};
    std::function<void()> &epilog{after};
};

class ObjectRenderPass : public RenderPass {
public:
    ObjectRenderPass(std::string name) : RenderPass(std::move(name)) {}
};

class CustomedRenderPass : public RenderPass {
public:
    CustomedRenderPass() : RenderPass("Customized Pass") {}
    void render() override;
    std::function<void()> render_func;
};

} // namespace render
} // namespace vernon

#endif
