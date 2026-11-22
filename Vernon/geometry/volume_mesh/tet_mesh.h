#ifndef VERNON_GEOMETRY_VOLUME_MESH_TET_MESH_H
#define VERNON_GEOMETRY_VOLUME_MESH_TET_MESH_H

#include "geometry/common/bound_tree.hpp"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief Where a point lies against a tetrahedron: the tet and the point's barycentric weights in it, one per corner,
/// summing to 1. A point outside the tet has a negative weight; the weights still reproduce it as the tet deforms
/// affinely.
struct TetLocation {
    u32 tet{};
    Eigen::Vector4d weights{Eigen::Vector4d::Zero()};
};

/// \brief A conforming tetrahedral mesh, as a deformable solid's simulation mesh is cooked: points and tets of four
/// corners each, every tet of positive volume (corner 3 on the side of face (0, 1, 2) its normal points to), every
/// face shared by at most two tets. Corner i's face is the one opposite it, wound outward (`face_corners`). Copies
/// share the data.
class TetMesh {
public:
    /// \brief per corner i the corners of the face opposite it, wound with the normal pointing out of the tet
    static constexpr std::array<std::array<u32, 3>, 4> face_corners = {{{1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1}}};

    /// \brief the mesh of `tets` over `positions`, failing on a corner out of range, a repeated corner, a tet of
    /// volume at most zero or a face more than two tets share
    static Result<TetMesh, std::string> create(std::vector<Eigen::Vector3d> positions,
                                               std::vector<std::array<u32, 4>> tets);

    usize pointCount() const { return data_->positions.size(); }
    usize tetCount() const { return data_->tets.size(); }
    const std::vector<Eigen::Vector3d> &positions() const { return data_->positions; }
    const std::vector<std::array<u32, 4>> &tets() const { return data_->tets; }
    /// \brief per tet, per corner i the tet across the face opposite corner i, -1 on the boundary
    const std::vector<std::array<i32, 4>> &neighbors() const { return data_->neighbors; }
    /// \brief the faces no two tets share, wound outward, in tet order then corner order, and the tet of each
    const std::vector<std::array<u32, 3>> &boundaryFaces() const { return data_->boundary_faces; }
    const std::vector<u32> &boundaryTets() const { return data_->boundary_tets; }
    /// \brief the points on the boundary, ascending
    const std::vector<u32> &boundaryPoints() const { return data_->boundary_points; }

    f64 volume(u32 tet) const;
    /// \brief `point`'s barycentric weights in `tet`
    Eigen::Vector4d weights(u32 tet, const Eigen::Vector3d &point) const;
    /// \brief the tet holding `point`, its weights each at least `-tolerance`; the lowest such tet when several do
    Option<TetLocation> locate(const Eigen::Vector3d &point, f64 tolerance = 1e-9) const;
    /// \brief the tet nearest `point` and the point's weights in it, which are a containing tet's when one holds it
    TetLocation nearest(const Eigen::Vector3d &point) const;
    /// \brief the tet whose least weight at `point` is greatest, the lowest of equal ones, and the weights there: the
    /// tet holding the point when one does, decided by the weights alone on a face several share
    TetLocation enclosing(const Eigen::Vector3d &point) const;

    /// \brief corners in range and distinct, volumes positive, `neighbors` agreeing both ways on a face each pair
    /// shares with opposite windings, the boundary every unshared face once, and the tree valid over the tets' bounds
    Result<Unit, std::string> validate() const;

private:
    struct Data {
        std::vector<Eigen::Vector3d> positions;
        std::vector<std::array<u32, 4>> tets;
        std::vector<std::array<i32, 4>> neighbors;
        std::vector<std::array<u32, 3>> boundary_faces;
        std::vector<u32> boundary_tets;
        std::vector<u32> boundary_points;
        BoundTree3d tree;
    };

    explicit TetMesh(std::shared_ptr<const Data> data) : data_(std::move(data)) {}

    std::shared_ptr<const Data> data_;
};

} // namespace vernon::geometry

#endif
