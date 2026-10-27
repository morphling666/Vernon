#ifndef VERNON_RENDER_TESTS_PROBE_GEOMETRY_KIND_H
#define VERNON_RENDER_TESTS_PROBE_GEOMETRY_KIND_H

#include "render/scene/geometry_kind.h"

#include <memory>
#include <string>

namespace vernon::render::testing {

struct ProbeInput : GeometryInput {};
struct ProbePayload : GeometryPayload {};

/// A kind of one fixed section and unit bounds, made of a `ProbeInput`; it has no Program variant, so it never draws.
class ProbeKind final : public GeometryKind {
public:
    explicit ProbeKind(std::string name) : GeometryKind(std::move(name), "tests.render:ProbeSurfaceData") {}

    Result<GeometryContent, std::string> make(const GeometryInput &input) const override {
        if (dynamic_cast<const ProbeInput *>(&input) == nullptr) {
            return Err(name() + " geometry is made of a ProbeInput");
        }
        GeometryContent content;
        content.sections = {{0, 3, 0}};
        content.bounds = geometry::AxisAlignedBound3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones());
        return Ok(std::move(content));
    }
};

inline GeometryDesc probeGeometry(GeometryKindId kind) { return {kind, std::make_shared<const ProbeInput>()}; }

} // namespace vernon::render::testing

#endif
