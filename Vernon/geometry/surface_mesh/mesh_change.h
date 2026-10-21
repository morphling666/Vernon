#ifndef VERNON_GEOMETRY_MESH_CHANGE_H
#define VERNON_GEOMETRY_MESH_CHANGE_H

#include "geometry/surface_mesh/mesh_attributes.h"

#include <vector>

namespace vernon::geometry {

/// \brief The journal of one recorded mesh edit (`SurfaceMesh::record`): the column changes it made, each holding the
/// state it replaced. It applies only to the mesh state it was recorded against: `undo` to the state after the edit,
/// `redo` to the state before it. Derived columns are not journaled; they turn stale and are recomputed.
class MeshChange {
public:
    MeshChange();
    MeshChange(MeshChange &&other) noexcept;
    MeshChange &operator=(MeshChange &&other) noexcept;
    MeshChange(const MeshChange &) = delete;
    MeshChange &operator=(const MeshChange &) = delete;
    ~MeshChange();

    bool empty() const { return entries_.empty(); }
    /// \brief the element bytes the journal holds; a whole column counts in full, even while a mesh shares it
    usize bytes() const;

    Result<Unit, std::string> undo(SurfaceMesh &mesh);
    Result<Unit, std::string> redo(SurfaceMesh &mesh);

private:
    friend class MeshAttributes;
    friend class SurfaceMesh;

    void applyAll(MeshAttributes &attributes, bool backward);

    std::vector<detail::JournalEntry> entries_;
    u64 before_{0};
    u64 after_{0};
};

} // namespace vernon::geometry

#endif
