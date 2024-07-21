#ifndef SHADING_STROKE
#define SHADING_STROKE

#include "shading_stroke.h"

namespace Vernon {
class EngraveStroke : public ShadingStroke {
public:
    EngraveStroke(Scene *sc);
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
};

} // namespace Vernon
#endif