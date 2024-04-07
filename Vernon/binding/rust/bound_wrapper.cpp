#include "bound_wrapper.h"
#include "geometry/common/boundbox.h"

namespace Vernon {

BoundWrapper::BoundWrapper() : _impl(std::make_unique<AnyWrapperImpl>()) {}

void BoundWrapper::instantiate_aabb_2_f32(const float *min_pos, const float *max_pos) const {
    Geometry::BoundBox2f *aabb2f = new Geometry::BoundBox2f(Eigen::Vector2f(min_pos), Eigen::Vector2f(max_pos));
    _impl->init<Geometry::BoundBox2f>(aabb2f);
}

void BoundWrapper::instantiate_aabb_3_f32(const float *min_pos, const float *max_pos) const {
    Geometry::BoundBox3f *aabb3f = new Geometry::BoundBox3f(Eigen::Vector3f(min_pos), Eigen::Vector3f(max_pos));
    _impl->init<Geometry::BoundBox3f>(aabb3f);
}

std::unique_ptr<BoundWrapper> new_bound() { return std::make_unique<BoundWrapper>(); }

} // namespace Vernon