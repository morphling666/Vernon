#include "mesh_change.h"

#include "mesh_journal.h"
#include "surface_mesh.h"

namespace vernon::geometry {

MeshChange::MeshChange() = default;
MeshChange::MeshChange(MeshChange &&other) noexcept = default;
MeshChange &MeshChange::operator=(MeshChange &&other) noexcept = default;
MeshChange::~MeshChange() = default;

usize MeshChange::bytes() const {
    usize total = 0;
    for (const detail::JournalEntry &journal : entries_) {
        std::visit(
            [&total](const auto &entry) {
                using Entry = std::decay_t<decltype(entry)>;
                if constexpr (std::is_same_v<Entry, detail::ElementsEntry>) {
                    total += entry.values->bytes() + entry.indices.size() * sizeof(u32);
                } else if constexpr (std::is_same_v<Entry, detail::SizeEntry>) {
                    for (const auto &tail : entry.tails) {
                        total += tail.second->bytes();
                    }
                } else if constexpr (std::is_same_v<Entry, detail::ColumnEntry>) {
                    if (entry.column) {
                        total += entry.column.unwrap().values->bytes();
                    }
                } else {
                    for (const auto &column : entry.columns) {
                        total += column.second.values->bytes();
                    }
                }
            },
            journal.value);
    }
    return total;
}

Result<Unit, std::string> MeshChange::undo(SurfaceMesh &mesh) {
    MeshAttributes &attributes = mesh.attributes_;
    if (attributes.recording_ != nullptr) {
        return Err(std::string("cannot undo while the mesh is recording"));
    }
    if (attributes.state_ != after_) {
        return Err(std::string("the mesh is not in the state this change left it in"));
    }
    applyAll(attributes, true);
    attributes.state_ = before_;
    return Ok(unit);
}

Result<Unit, std::string> MeshChange::redo(SurfaceMesh &mesh) {
    MeshAttributes &attributes = mesh.attributes_;
    if (attributes.recording_ != nullptr) {
        return Err(std::string("cannot redo while the mesh is recording"));
    }
    if (attributes.state_ != before_) {
        return Err(std::string("the mesh is not in the state this change was recorded against"));
    }
    applyAll(attributes, false);
    attributes.state_ = after_;
    return Ok(unit);
}

void MeshChange::applyAll(MeshAttributes &attributes, bool backward) {
    if (backward) {
        for (auto entry = entries_.rbegin(); entry != entries_.rend(); ++entry) {
            attributes.apply(*entry);
        }
    } else {
        for (detail::JournalEntry &entry : entries_) {
            attributes.apply(entry);
        }
    }
}

} // namespace vernon::geometry
