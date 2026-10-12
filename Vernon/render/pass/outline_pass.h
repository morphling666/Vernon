#ifndef VERNON_OUTLINE_PASS_H
#define VERNON_OUTLINE_PASS_H

#include "render/render_pass.h"
#include "render/shader/shader.h"
#include <unordered_map>

namespace vernon {
class Object;
}

namespace vernon::render {

class MeshPreProcessor;

/// \brief Outline pass: cull front faces, expand along normal, draw solid color.
/// TODO: migrate to MeshPreProcessor-based rendering
class OutlinePass : public render::RenderPass {
public:
    OutlinePass(RenderContext *content, MeshPreProcessor *preprocessor,
                Eigen::Vector3f color = Eigen::Vector3f(0.3, 0.8, 1.0));
    void setColor(Eigen::Vector3f color);
    void addObject(Object *obj);
    void render() override;
    void clear();

private:
    RenderContext *ctx_;
    Eigen::Vector3f color_;
    MeshPreProcessor *preprocessor_;
    Shader shader_;
};

} // namespace vernon::render
#endif