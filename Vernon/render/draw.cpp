#include "draw.h"
#include "geometry/arrow.h"
#include "scene/scene.h"

namespace Vernon {

void drawArrow(const Eigen::Vector3f &start_point, const Eigen::Vector3f &direction, const Eigen::Vector3f &color,
               Scene *scene) {
    std::shared_ptr<Geometry::Arrow> arrow = std::make_shared<Geometry::Arrow>();
    arrow->paintColor(color);
    Eigen::Vector3f axis = Eigen::Vector3f(0, 1, 0).cross(direction).normalized();
    float angle = std::acos(direction.y() / direction.norm());
    arrow->rotate(angle, axis);
    arrow->translate(start_point);
    // arrow->render(scene);
}

} // namespace Vernon