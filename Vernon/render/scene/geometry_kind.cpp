#include "render/scene/geometry_kind.h"

#include "render/scene/builtin_geometry_kinds.h"
#include "render/scene/named_registry.h"

namespace vernon::render {
namespace {

NamedRegistry<GeometryKind> &registry() {
    static NamedRegistry<GeometryKind> instance("geometry kind",
                                                {&detail::makeStaticMeshKind, &detail::makeSkinnedMeshKind,
                                                 &detail::makeDeformedMeshKind, &detail::makeTerrainKind});
    return instance;
}

} // namespace

GeometryKind::GeometryKind(std::string name, std::string surface_data)
    : name_(std::move(name)), surface_data_(std::move(surface_data)) {}

Result<Unit, std::string> GeometryKind::checkWrite(const Geometry &, const Geometry &) const {
    return Err(name() + " geometry is never written in place");
}

bool GeometryKind::samePayload(const GeometryPayload *left, const GeometryPayload *right) const {
    return left == nullptr && right == nullptr;
}

Result<geometry::AxisAlignedBound3f, std::string>
GeometryKind::kindDataBounds(const Geometry &geometry, const GeometryKindData *kind_data) const {
    if (kind_data != nullptr) {
        return Err(name() + " geometry is drawn without kind data");
    }
    return Ok(geometry.bounds);
}

Result<GeometryKindId, std::string> registerGeometryKind(std::unique_ptr<const GeometryKind> kind) {
    return registry().add(std::move(kind));
}

Result<GeometryKindId, std::string> geometryKind(std::string_view name) { return registry().find(name); }

std::vector<GeometryKindId> geometryKinds() { return registry().all(); }

} // namespace vernon::render
