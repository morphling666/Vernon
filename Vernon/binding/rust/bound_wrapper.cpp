#include "bound_wrapper.h"
#include "geometry/common/boundbox.h"

namespace Vernon {

BoundWrapper::BoundWrapperImpl::~BoundWrapperImpl() { dtor(); }

BoundWrapper::BoundWrapper() : _impl(std::make_unique<BoundWrapper::BoundWrapperImpl>()) {}

void BoundWrapper::instantiate_aabb_2_f32(const float *min_pos, const float *max_pos) const {
    Geometry::BoundBox2f *aabb2f = new Geometry::BoundBox2f(Eigen::Vector2f(min_pos), Eigen::Vector2f(max_pos));
    _impl->ptr = aabb2f;
    _impl->type_hash = typeid(Geometry::BoundBox2f).hash_code();
    _impl->dtor = [aabb2f]() { delete aabb2f; };
}

void BoundWrapper::instantiate_aabb_3_f32(const float *min_pos, const float *max_pos) const {
    Geometry::BoundBox3f *aabb3f = new Geometry::BoundBox3f(Eigen::Vector3f(min_pos), Eigen::Vector3f(max_pos));
    _impl->ptr = aabb3f;
    _impl->type_hash = typeid(Geometry::BoundBox3f).hash_code();
    _impl->dtor = [aabb3f]() { delete aabb3f; };
}

std::unique_ptr<BoundWrapper> new_bound() { return std::make_unique<BoundWrapper>(); }

} // namespace Vernon