#pragma once
#ifndef BOUND_WRAPPER_H
#define BOUND_WRAPPER_H

#include "common.h"

namespace Vernon {

class UIElement;

class BoundWrapper {
public:
    BoundWrapper();
    void instantiate_aabb_2_f32(const float *min_pos, const float *max_pos) const;
    void instantiate_aabb_3_f32(const float *min_pos, const float *max_pos) const;
    template <typename T> T *cast() const {
        if (typeid(T).hash_code() == _impl->type_hash) {
            return reinterpret_cast<T *>(_impl->ptr);
        }
        return nullptr;
    }

private:
    std::unique_ptr<AnyWrapperImpl> _impl;
};

std::unique_ptr<BoundWrapper> new_bound();

} // namespace Vernon
#endif