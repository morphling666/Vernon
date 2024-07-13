#ifndef IBL_PASS_H
#define IBL_PASS_H

#include "mesh_pass.h"

namespace Vernon {
namespace Render {

/// \brief image-based-lighting, environment map as ambient lighting
class IBLPass : public RenderPass {
public:
    IBLPass();

protected:
    int resolution_width;
    int resolution_height;
};

} // namespace Render
} // namespace Vernon

#endif