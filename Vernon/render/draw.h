#ifndef DRAW_h
#define DRAW_h

#include <Eigen/Eigen>

namespace vernon {

class Scene;

void drawArrow(const Eigen::Vector3f &start_point, const Eigen::Vector3f &direction, const Eigen::Vector3f &color,
               Scene *scene);

} // namespace vernon

#endif