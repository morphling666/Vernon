#ifndef OBJECT_OUTLINING_H
#define OBJECT_OUTLINING_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

class ObjectOutliningPass : public RenderPass {
public:
    ObjectOutliningPass() : ObjectOutliningPass("Object Outlining Pass") {}
    ObjectOutliningPass(const std::string_view &name);
    void update();
};

} // namespace Render
} // namespace Vernon

#endif