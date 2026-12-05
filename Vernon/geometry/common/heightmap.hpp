#ifndef VERNON_GEOMETRY_COMMON_HEIGHTMAP_HPP
#define VERNON_GEOMETRY_COMMON_HEIGHTMAP_HPP

#include "geometry/common/mesh_triangle.hpp"

#include <memory>

namespace vernon::geometry {

/// \brief Heights z over a regular grid in the local xy plane, centered on the origin: vertex (row, col) sits at
/// x = col * cell.x - size.x / 2, y = row * cell.y - size.y / 2, with rows along y and columns along x. Each cell
/// splits along the diagonal from (row, col + 1) to (row + 1, col) into triangle 0, (row, col), (row, col + 1),
/// (row + 1, col), and triangle 1, (row + 1, col + 1), (row + 1, col), (row, col + 1), both ccw about +z.
///
/// Features: vertex row * cols + col; edge 3 v + k of vertex v runs along +x (k = 0), along +y (k = 1), or is the
/// diagonal of the cell whose lowest corner v is (k = 2); face 2 c + t is triangle t of cell c = row * (cols - 1) +
/// col. Copies share the heights.
template <typename T> class Heightmap {
public:
    using Vector = Eigen::Vector3<T>;

    Heightmap(Eigen::MatrixX<T> heights, Eigen::Vector2<T> cell_size)
        : data_(std::make_shared<const Data>(std::move(heights), std::move(cell_size))) {}

    int rows() const { return static_cast<int>(data_->heights.rows()); }
    int cols() const { return static_cast<int>(data_->heights.cols()); }
    const Eigen::MatrixX<T> &heights() const { return data_->heights; }
    const Eigen::Vector2<T> &cellSize() const { return data_->cell_size; }
    Eigen::Vector2<T> size() const {
        return data_->cell_size.cwiseProduct(Eigen::Vector2<T>(static_cast<T>(cols() - 1), static_cast<T>(rows() - 1)));
    }
    Vector vertex(int row, int col) const { return data_->vertex(row, col); }

    /// \brief the surface height over (x, y), none outside the grid
    Option<T> sampleHeight(T x, T y) const {
        const Option<MeshTriangle<T>> found = triangleAt(x, y);
        if (!found) {
            return none;
        }
        const Vector normal = found->normal();
        return found->corners[0].z() -
               (((normal.x() * (x - found->corners[0].x())) + (normal.y() * (y - found->corners[0].y()))) / normal.z());
    }
    /// \brief the upward normal of the triangle over (x, y), none outside the grid
    Option<Vector> sampleNormal(T x, T y) const {
        const Option<MeshTriangle<T>> found = triangleAt(x, y);
        return found ? Option<Vector>(found->normal()) : Option<Vector>(none);
    }

    MeshTriangle<T> triangle(int row, int col, int half) const { return data_->triangle(row, col, half); }
    /// \brief calls `visit(triangle)` for the triangles of the cells under `box` whose heights reach into it
    template <typename Visit> void forEachTriangle(const AxisAlignedBound3<T> &box, Visit &&visit) const {
        const Eigen::Vector2<T> origin = -size() / 2;
        const auto range = [&](int axis, int count) {
            const T low = (box.minVertex()(axis) - origin(axis)) / data_->cell_size(axis);
            const T high = (box.maxVertex()(axis) - origin(axis)) / data_->cell_size(axis);
            return std::make_pair(std::max(0, static_cast<int>(std::floor(low))),
                                  std::min(count - 2, static_cast<int>(std::floor(high))));
        };
        const auto [col_first, col_last] = range(0, cols());
        const auto [row_first, row_last] = range(1, rows());
        for (int row = row_first; row <= row_last; ++row) {
            for (int col = col_first; col <= col_last; ++col) {
                const auto &h = data_->heights;
                const T low = std::min({h(row, col), h(row, col + 1), h(row + 1, col), h(row + 1, col + 1)});
                const T high = std::max({h(row, col), h(row, col + 1), h(row + 1, col), h(row + 1, col + 1)});
                if (high < box.minVertex().z() || low > box.maxVertex().z()) {
                    continue;
                }
                visit(data_->triangle(row, col, 0));
                visit(data_->triangle(row, col, 1));
            }
        }
    }

    AxisAlignedBound3<T> aabb() const {
        const Eigen::Vector2<T> half = size() / 2;
        return AxisAlignedBound3<T>(Vector(-half.x(), -half.y(), data_->heights.minCoeff()),
                                    Vector(half.x(), half.y(), data_->heights.maxCoeff()));
    }
    SphereBound3<T> sphereBound() const {
        const AxisAlignedBound3<T> bound = aabb();
        return SphereBound3<T>(bound.sizes().norm() / 2, bound.center());
    }

private:
    struct Data {
        Data(Eigen::MatrixX<T> grid, Eigen::Vector2<T> cell) : heights(std::move(grid)), cell_size(std::move(cell)) {
            const int cell_count = static_cast<int>((heights.rows() - 1) * (heights.cols() - 1));
            active.assign(2 * static_cast<usize>(std::max(cell_count, 0)), 0b111);
            for (int row = 0; row + 1 < heights.rows(); ++row) {
                for (int col = 0; col + 1 < heights.cols(); ++col) {
                    active[faceId(row, col, 0)] = activeEdges(row, col, 0);
                    active[faceId(row, col, 1)] = activeEdges(row, col, 1);
                }
            }
        }

        int cols() const { return static_cast<int>(heights.cols()); }
        u32 vertexId(int row, int col) const { return static_cast<u32>((row * cols()) + col); }
        u32 faceId(int row, int col, int half) const {
            return static_cast<u32>((2 * ((row * (cols() - 1)) + col)) + half);
        }
        Vector vertex(int row, int col) const {
            const Eigen::Vector2<T> half_size = cell_size.cwiseProduct(Eigen::Vector2<T>(
                                                    static_cast<T>(cols() - 1), static_cast<T>(heights.rows() - 1))) /
                                                2;
            return Vector((static_cast<T>(col) * cell_size.x()) - half_size.x(),
                          (static_cast<T>(row) * cell_size.y()) - half_size.y(), heights(row, col));
        }

        /// \brief corners as (row, col) offsets from the cell's lowest corner, and each edge's id as (offset, k)
        static constexpr std::array<std::array<std::array<int, 2>, 3>, 2> corner_offsets{
            {{{{0, 0}, {0, 1}, {1, 0}}}, {{{1, 1}, {1, 0}, {0, 1}}}}};
        static constexpr std::array<std::array<std::array<int, 3>, 3>, 2> edge_offsets{
            {{{{0, 0, 0}, {0, 0, 2}, {0, 0, 1}}}, {{{1, 0, 0}, {0, 0, 2}, {0, 1, 1}}}}};

        MeshTriangle<T> triangle(int row, int col, int half) const {
            MeshTriangle<T> result;
            for (int i = 0; i < 3; ++i) {
                const auto &corner = corner_offsets[half][i];
                const auto &edge = edge_offsets[half][i];
                result.corners[i] = vertex(row + corner[0], col + corner[1]);
                result.vertex_features[i] = Feature{FeatureKind::Vertex, vertexId(row + corner[0], col + corner[1])};
                result.edge_features[i] = Feature{FeatureKind::Edge, (3 * vertexId(row + edge[0], col + edge[1])) +
                                                                         static_cast<u32>(edge[2])};
            }
            result.face = Feature{FeatureKind::Face, faceId(row, col, half)};
            if (!active.empty()) {
                result.active_edges = active[result.face.id];
            }
            return result;
        }

        /// \brief Edge 1 is the cell's diagonal, shared with the cell's other triangle; edge 0 and edge 2 border the
        /// neighboring cells below and left of triangle 0, above and right of triangle 1. Grid borders are active.
        u8 activeEdges(int row, int col, int half) const {
            const MeshTriangle<T> self = triangle(row, col, half);
            const int other = 1 - half;
            const int step = half == 0 ? -1 : 1;
            const std::array<std::array<int, 2>, 3> neighbor_cells{{{row + step, col}, {row, col}, {row, col + step}}};
            u8 bits = 0;
            for (int edge = 0; edge < 3; ++edge) {
                const auto &cell = neighbor_cells[edge];
                if (cell[0] < 0 || cell[1] < 0 || cell[0] + 1 >= heights.rows() || cell[1] + 1 >= heights.cols()) {
                    bits |= static_cast<u8>(1U << edge);
                    continue;
                }
                const MeshTriangle<T> neighbor = triangle(cell[0], cell[1], other);
                // the neighbor shares its corresponding edge, so its corner opposite that edge is the one off it
                const Vector &across = neighbor.corners[(edge + 2) % 3];
                if (geometry::edgeActive<T>(self.normal(), self.corners[edge], self.corners[(edge + 1) % 3], across,
                                            neighbor.normal())) {
                    bits |= static_cast<u8>(1U << edge);
                }
            }
            return bits;
        }

        Eigen::MatrixX<T> heights;
        Eigen::Vector2<T> cell_size;
        std::vector<u8> active;
    };

    Option<MeshTriangle<T>> triangleAt(T x, T y) const {
        const Eigen::Vector2<T> grid = (Eigen::Vector2<T>(x, y) + (size() / 2)).cwiseQuotient(data_->cell_size);
        const T eps = utils::epsilon<T>();
        if (grid.x() < -eps || grid.y() < -eps || grid.x() > static_cast<T>(cols() - 1) + eps ||
            grid.y() > static_cast<T>(rows() - 1) + eps) {
            return none;
        }
        const int col = std::clamp(static_cast<int>(std::floor(grid.x())), 0, cols() - 2);
        const int row = std::clamp(static_cast<int>(std::floor(grid.y())), 0, rows() - 2);
        const T u = grid.x() - static_cast<T>(col);
        const T v = grid.y() - static_cast<T>(row);
        return data_->triangle(row, col, u + v <= 1 ? 0 : 1);
    }

    std::shared_ptr<const Data> data_;
};

using Heightmapf = Heightmap<float>;
using Heightmapd = Heightmap<double>;

} // namespace vernon::geometry

#endif
