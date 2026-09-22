#ifndef RENDER_H
#define RENDER_H

#include "utils/module.h"

#include <functional>
#include <string>

namespace vernon {

class Scene;
class Camera;

namespace render {

struct RenderContext {
    Scene *scene{nullptr};
    Camera *camera{nullptr};
};

class RenderPass : public utils::Module {
public:
    template <typename... InputT>
    RenderPass(std::string name, const InputT &...inputs) : utils::Module(inputs...), _name(std::move(name)) {
        prolog = []() {};
        epilog = []() {};
    }
    const std::string &name() const { return _name; }
    static void renderQuad();
    virtual void update() {}
    virtual void render();
    virtual ~RenderPass() {}
    // customized action before render()
    std::function<void()> prolog;
    // customized action after render() finish
    std::function<void()> epilog;

protected:
    std::string _name;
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
