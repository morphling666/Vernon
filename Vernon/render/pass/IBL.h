#ifndef IBL_PASS_H
#define IBL_PASS_H

#include "render/render_pass.h"

namespace vernon {
namespace render {

/// \brief image-based-lighting, environment map as ambient lighting
class IBLPass : public RenderPass {
public:
    IBLPass();

protected:
    int resolution_width;
    int resolution_height;
};

} // namespace render
} // namespace vernon

#endif