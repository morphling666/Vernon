#pragma once
#ifndef PRIMITIVE_WRAPPER_H
#define PRIMITIVE_WRAPPER_H

#include "common.h"

namespace vernon {

namespace geometry {
class Primitive;
}

class PrimitiveWrapper {
public:
    PrimitiveWrapper(std::uint32_t ptype);
    void set_plane(float width, float height) const;
    void set_cube(float width, float height, float depth) const;
    void set_sphere(float radius) const;
    void translate(const float *translation) const;
    void rotate(float angle, const float *axis) const;
    void scale(const float *sc) const;
    void add_vertex(std::int32_t vid, const float *pos) const;
    void add_face(std::int32_t fid, rust::Slice<const std::int32_t> orient_vertex_seq) const;
    void finalize() const;
    std::shared_ptr<geometry::Primitive> get_primitive();

private:
    class PrimitiveWrapperImpl;
    std::shared_ptr<PrimitiveWrapperImpl> _impl;
};

std::unique_ptr<PrimitiveWrapper> new_primitive(std::uint32_t ptype);

} // namespace vernon

#endif