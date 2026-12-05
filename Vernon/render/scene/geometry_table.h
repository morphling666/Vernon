#ifndef VERNON_RENDER_GEOMETRY_TABLE_H
#define VERNON_RENDER_GEOMETRY_TABLE_H

#include "render/scene/generational_table.h"
#include "render/scene/geometry_kind.h"
#include "render/scene/render_scene.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// CPU table of drawable geometry behind `GeometryHandle`. Device buffers and binding sets are GPU mirrors keyed by
/// slot and row revision, owned by the frame that draws them.
class GeometryTable {
public:
    using Row = GenerationalTable<GeometryTag, Geometry>::Row;

    Result<GeometryHandle, std::string> add(const GeometryDesc &desc);
    Result<Unit, std::string> set(GeometryHandle handle, const GeometryDesc &desc);
    /// Replaces the input of a Dynamic row with one its kind can write in place (`writeGeometry`), typically an edited
    /// copy of the current one, so that mirrors upload only what was written since. A producer whose topology changes
    /// makes a new revision with `set` instead. Proxies of the row keep the local bounds they were given, so a write
    /// that moves the bounds must be followed by `RenderScene::setGeometry`.
    Result<Unit, std::string> write(GeometryHandle handle, std::shared_ptr<const GeometryInput> input);
    // The same for a geometry `makeGeometry` already made (a mesh record's), which is not made again.
    Result<GeometryHandle, std::string> add(Geometry made);
    Result<Unit, std::string> set(GeometryHandle handle, Geometry made);
    Result<Unit, std::string> write(GeometryHandle handle, Geometry made);
    Result<Unit, std::string> remove(GeometryHandle handle) { return rows_.remove(handle); }

    bool contains(GeometryHandle handle) const { return rows_.contains(handle); }
    ConstOptionRef<Row> find(GeometryHandle handle) const { return rows_.find(handle); }
    const std::vector<Row> &rows() const { return rows_.rows(); }
    usize size() const { return rows_.size(); }
    usize slotCapacity() const { return rows_.slotCapacity(); }

    Result<Unit, std::string> validate() const;

private:
    GenerationalTable<GeometryTag, Geometry> rows_;
};

/// Checks a description, whose kind must be registered, and has the kind derive the row.
Result<Geometry, std::string> makeGeometry(const GeometryDesc &desc);
/// The description `geometry` was made of.
GeometryDesc describe(const Geometry &geometry);
/// Checks that `next` can replace `current` in place: both Dynamic, of one kind, and what the kind writes in place.
Result<Unit, std::string> checkWrite(const Geometry &current, const Geometry &next);
/// What a Dynamic `current` becomes when `input` replaces its input in place.
Result<Geometry, std::string> writeGeometry(const Geometry &current, std::shared_ptr<const GeometryInput> input);
/// Checks that `geometry` is what `makeGeometry` makes of its description and was written in place only if Dynamic.
Result<Unit, std::string> validateGeometry(const Geometry &geometry);

} // namespace vernon::render

#endif
