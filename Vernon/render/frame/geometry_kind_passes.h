#ifndef VERNON_RENDER_GEOMETRY_KIND_PASSES_H
#define VERNON_RENDER_GEOMETRY_KIND_PASSES_H

#include "backends/device_buffer.h"
#include "render/frame/frame_values.h"
#include "render/material/asset/material_asset.h"
#include "render/material/asset/material_binding.h"
#include "render/scene/geometry_kind.h"
#include "render/scene/render_scene.h"

#include <memory>
#include <string>
#include <string_view>
#include <unordered_set>

namespace vernon::render {

/// The Program variant axis `kind` selects; its views live as long as the registered kind, the whole process.
inline material::GeometryIdentity geometryIdentity(GeometryKindId kind) { return {kind->name(), kind->surfaceData()}; }

using SealedSet = std::shared_ptr<const program::ProgramSealedBindingSet>;
/// The sets a validation found live, which recorded draws may bind.
using LiveSets = std::unordered_set<const program::ProgramSealedBindingSet *>;

constexpr u32 vertex_buffer_usage = VERNON_HAL_BUFFER_STORAGE | VERNON_HAL_BUFFER_VERTEX;

Result<SealedSet, std::string> sealSet(const program::ProgramBindingSet &set, const ConformedProgram &pipeline);

/// The indexed draw of `section` from a buffer of 32-bit triangle indices.
program::ProgramIndexedDraw indexedDraw(const std::shared_ptr<backend::DeviceBuffer> &indices,
                                        const GeometrySection &section);

/// What a frame half reaches of the scene passes that own it.
class GeometryPassContext {
public:
    virtual ~GeometryPassContext() = default;
    /// The depth pipeline of `kind`. Every pipeline of a kind reads the same `geometry.*` endpoints, so a geometry set
    /// sealed for it serves them all.
    virtual Result<const ConformedProgram *, std::string> depthPipeline(GeometryKindId kind) = 0;
    /// The forward pipeline of `kind` for the forward placeholder material; every color pipeline of a kind reads the
    /// same `geometry_data.*` endpoints, so a surface data set sealed for it serves them all.
    virtual Result<const ConformedProgram *, std::string> forwardPipeline(GeometryKindId kind) = 0;
    virtual material::MaterialResourceResolver &materialResources() = 0;
    /// Counts a geometry set built for one proxy's kind data.
    virtual void countKindDataUpload() = 0;
};

/// One geometry row on the device.
class GeometryRowMirror {
public:
    virtual ~GeometryRowMirror() = default;
    virtual program::ProgramIndexedDraw draw(const GeometrySection &section) const = 0;
    /// The geometry set `proxy`, a proxy of the row, draws with; kinds with kind data build one per proxy.
    virtual Result<const SealedSet *, std::string> geometrySet(const RenderProxy &proxy,
                                                               GeometryPassContext &context) = 0;
    /// The `geometry_data.*` set of the color passes; null for kinds whose surfaces read none.
    virtual SealedSet surfaceData() const { return nullptr; }
    /// Uploads `geometry`, a write of the mirrored Dynamic row, in place; returns the bytes uploaded.
    virtual Result<u64, std::string> write(const Geometry &geometry);
    /// Checks the mirror and adds the geometry sets it hands out to `geometry_sets`.
    virtual Result<Unit, std::string> validate(LiveSets &geometry_sets) const = 0;
};

/// What a frame half keeps in one ScenePasses: the state its rows share, and per-proxy mirrors of kind data.
class GeometryKindState {
public:
    virtual ~GeometryKindState() = default;
    /// Mirrors a row of the kind. The mirror may refer to this state, which outlives it.
    virtual Result<std::unique_ptr<GeometryRowMirror>, std::string> mirror(const Geometry &geometry,
                                                                           GeometryPassContext &context) = 0;
    /// Drops what the state holds for the proxy of `slot`, which was removed.
    virtual void removeProxy(u32 slot);
    /// Checks the shared state and adds the geometry sets it hands out to `geometry_sets`.
    virtual Result<Unit, std::string> validate(LiveSets &geometry_sets) const;
};

/// What draws a geometry kind's rows: registered once per process under the kind's name, separately from the kind
/// because the CPU tables must not depend on the frame.
class GeometryKindPasses {
public:
    /// `surface_data`: whether the kind's color draws bind a `geometry_data.*` set.
    GeometryKindPasses(std::string name, bool surface_data) : name_(std::move(name)), surface_data_(surface_data) {}
    virtual ~GeometryKindPasses() = default;
    GeometryKindPasses(const GeometryKindPasses &) = delete;
    GeometryKindPasses &operator=(const GeometryKindPasses &) = delete;

    const std::string &name() const { return name_; }
    bool surfaceData() const { return surface_data_; }
    virtual std::unique_ptr<GeometryKindState> makeState() const = 0;

private:
    std::string name_;
    bool surface_data_;
};

/// Registers `passes` for the process under its kind's name, which must be free.
Result<const GeometryKindPasses *, std::string>
registerGeometryKindPasses(std::unique_ptr<const GeometryKindPasses> passes);
/// The frame half registered under `name`.
Result<const GeometryKindPasses *, std::string> geometryKindPasses(std::string_view name);

/// The set every proxy of a row of a kind without kind data draws with.
Result<const SealedSet *, std::string> sharedGeometrySet(const RenderProxy &proxy, const SealedSet &set);

} // namespace vernon::render

#endif
