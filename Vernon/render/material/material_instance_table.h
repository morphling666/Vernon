#ifndef VERNON_RENDER_MATERIAL_INSTANCE_TABLE_H
#define VERNON_RENDER_MATERIAL_INSTANCE_TABLE_H

#include "render/material/asset/material_asset.h"
#include "render/scene/generational_table.h"
#include "render/scene/render_scene.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// The material instances proxy sections reference through `MaterialInstanceHandle`. Binding sets are GPU mirrors
/// keyed by slot and row revision, owned by the frame that draws them.
class MaterialInstanceTable {
public:
    using Instance = std::shared_ptr<const material::MaterialInstance>;
    using Row = GenerationalTable<MaterialInstanceTag, Instance>::Row;

    Result<MaterialInstanceHandle, std::string> add(Instance instance) {
        if (instance == nullptr) {
            return Err("Material instance table rows require an instance");
        }
        return rows_.add(std::move(instance));
    }
    Result<Unit, std::string> set(MaterialInstanceHandle handle, Instance instance) {
        if (instance == nullptr) {
            return Err("Material instance table rows require an instance");
        }
        return rows_.replace(handle, std::move(instance));
    }
    Result<Unit, std::string> remove(MaterialInstanceHandle handle) { return rows_.remove(handle); }

    bool contains(MaterialInstanceHandle handle) const { return rows_.contains(handle); }
    ConstOptionRef<Row> find(MaterialInstanceHandle handle) const { return rows_.find(handle); }
    const std::vector<Row> &rows() const { return rows_.rows(); }
    usize size() const { return rows_.size(); }
    usize slotCapacity() const { return rows_.slotCapacity(); }

    Result<Unit, std::string> validate() const {
        for (const Row &row : rows_.rows()) {
            if (row.value == nullptr) {
                return Err("Material instance table row has no instance");
            }
        }
        return rows_.validate();
    }

private:
    GenerationalTable<MaterialInstanceTag, Instance> rows_;
};

} // namespace vernon::render

#endif
