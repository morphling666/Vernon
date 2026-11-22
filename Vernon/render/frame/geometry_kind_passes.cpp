#include "render/frame/geometry_kind_passes.h"

#include "render/frame/builtin_geometry_passes.h"
#include "render/scene/named_registry.h"

namespace vernon::render {
namespace {

NamedRegistry<GeometryKindPasses> &registry() {
    static NamedRegistry<GeometryKindPasses> instance("frame half of geometry kind",
                                                      {&detail::makeStaticMeshPasses, &detail::makeSkinnedMeshPasses,
                                                       &detail::makeDeformedMeshPasses, &detail::makeParticleMeshPasses,
                                                       &detail::makeTerrainPasses});
    return instance;
}

} // namespace

Result<SealedSet, std::string> sealSet(const program::ProgramBindingSet &set, const ConformedProgram &pipeline) {
    auto sealed = set.seal(pipeline.pipeline);
    if (!sealed) {
        return Err(std::move(sealed).unwrap_err());
    }
    return Ok(SealedSet(std::move(sealed).unwrap()));
}

program::ProgramIndexedDraw indexedDraw(const std::shared_ptr<backend::DeviceBuffer> &indices,
                                        const GeometrySection &section) {
    program::ProgramIndexBinding index{indices->handle(), 0, indices->byteSize(), section.index_count, indices};
    return {std::move(index), section.first_index * sizeof(u32)};
}

Result<u64, std::string> GeometryRowMirror::write(const Geometry &) {
    return Err(std::string("rows of this kind are never written in place"));
}

void GeometryKindState::removeProxy(u32) {}

Result<Unit, std::string> GeometryKindState::validate(LiveSets &) const { return Ok(unit); }

Result<const GeometryKindPasses *, std::string>
registerGeometryKindPasses(std::unique_ptr<const GeometryKindPasses> passes) {
    return registry().add(std::move(passes));
}

Result<const GeometryKindPasses *, std::string> geometryKindPasses(std::string_view name) {
    return registry().find(name);
}

Result<const SealedSet *, std::string> sharedGeometrySet(const RenderProxy &proxy, const SealedSet &set) {
    if (proxy.kind_data != nullptr) {
        return Err(std::string("render proxy has kind data its geometry's kind draws without"));
    }
    return Ok(&set);
}

} // namespace vernon::render
