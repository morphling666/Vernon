#ifndef VERNON_HEIGHTMAP_COLLIDER_H
#define VERNON_HEIGHTMAP_COLLIDER_H

#include "collider.hpp"

namespace vernon {
namespace geometry {

template <typename T> class HeightmapCollider;

/// Heightmap collider: vertex-based heights on a regular grid in the XZ plane,
/// Y = up. Each quad cell is split into two triangles using the consistent
/// diagonal (lower-left to upper-right).
///
/// Local-space layout (centered at origin):
///   x in [-size.x/2, +size.x/2]
///   z in [-size.y/2, +size.y/2]
///   y = heightmap(row, col)
///
/// Matrix convention: row = Z axis index, col = X axis index.
///   rows = heightmap.rows(), cols = heightmap.cols()
///   size = cell_size * (cols-1, rows-1)
template <typename T> class HeightmapCollider : public ShapeTrait3<T> {
public:
    HeightmapCollider(Eigen::MatrixX<T> heightmap, Eigen::Vector2<T> cell_size)
        : ShapeTrait3<T>(), heightmap_(std::move(heightmap)), cell_size_(std::move(cell_size)),
          size_(cell_size_.x() * (cols() - 1), cell_size_.y() * (rows() - 1)) {
        buildBounds();
    }

    int rows() const { return static_cast<int>(heightmap_.rows()); }
    int cols() const { return static_cast<int>(heightmap_.cols()); }
    const Eigen::Vector2<T> &cellSize() const { return cell_size_; }
    const Eigen::Vector2<T> &size() const { return size_; }

    /// World-space position of vertex (row, col) in local frame
    Eigen::Vector3<T> vertexPosition(int row, int col) const {
        return {(-size_.x() / 2) + (col * cell_size_.x()), heightmap_(row, col),
                (-size_.y() / 2) + (row * cell_size_.y())};
    }

    /// Sample height at an arbitrary local-space (x, z) position with
    /// barycentric interpolation on the triangle containing the point.
    /// Returns nullopt if (x, z) is outside the heightmap extent.
    Option<T> sampleHeight(T pos_x, T pos_z) const {
        T frac_x = (pos_x + size_.x() / 2) / cell_size_.x();
        T frac_z = (pos_z + size_.y() / 2) / cell_size_.y();

        int col0 = static_cast<int>(std::floor(frac_x));
        int row0 = static_cast<int>(std::floor(frac_z));

        if (col0 < 0 || col0 >= cols() - 1 || row0 < 0 || row0 >= rows() - 1) {
            if (col0 == cols() - 1 && utils::isZero(frac_x - col0)) {
                --col0;
            } else if (row0 == rows() - 1 && utils::isZero(frac_z - row0)) {
                --row0;
            } else {
                return std::nullopt;
            }
        }

        T cell_u = frac_x - col0; // fractional x within cell [0,1]
        T cell_v = frac_z - row0; // fractional z within cell [0,1]

        T height_00 = heightmap_(row0, col0);
        T height_01 = heightmap_(row0, col0 + 1);
        T height_10 = heightmap_(row0 + 1, col0);
        T height_11 = heightmap_(row0 + 1, col0 + 1);

        // Triangle split diagonal from (row0,col0) to (row0+1,col0+1)
        if (cell_u + cell_v <= 1) {
            return height_00 + (cell_u * (height_01 - height_00)) + (cell_v * (height_10 - height_00));
        }
        return height_11 + ((1 - cell_u) * (height_10 - height_11)) + ((1 - cell_v) * (height_01 - height_11));
    }

    /// Get the triangle normal at local-space (x, z).
    /// Returns nullopt if outside the heightmap.
    std::optional<Eigen::Vector3<T>> sampleNormal(T pos_x, T pos_z) const {
        T frac_x = (pos_x + size_.x() / 2) / cell_size_.x();
        T frac_z = (pos_z + size_.y() / 2) / cell_size_.y();

        int col0 = static_cast<int>(std::floor(frac_x));
        int row0 = static_cast<int>(std::floor(frac_z));

        if (col0 < 0 || col0 >= cols() - 1 || row0 < 0 || row0 >= rows() - 1) {
            if (col0 == cols() - 1 && utils::isZero(frac_x - col0)) {
                --col0;
            } else if (row0 == rows() - 1 && utils::isZero(frac_z - row0)) {
                --row0;
            } else {
                return std::nullopt;
            }
        }

        T cell_u = frac_x - col0;
        T cell_v = frac_z - row0;

        Eigen::Vector3<T> vert_00 = vertexPosition(row0, col0);
        Eigen::Vector3<T> vert_01 = vertexPosition(row0, col0 + 1);
        Eigen::Vector3<T> vert_10 = vertexPosition(row0 + 1, col0);
        Eigen::Vector3<T> vert_11 = vertexPosition(row0 + 1, col0 + 1);

        if (cell_u + cell_v <= 1) {
            Eigen::Vector3<T> edge_a = vert_01 - vert_00;
            Eigen::Vector3<T> edge_b = vert_10 - vert_00;
            return edge_a.cross(edge_b).normalized();
        }
        Eigen::Vector3<T> edge_a = vert_10 - vert_11;
        Eigen::Vector3<T> edge_b = vert_01 - vert_11;
        return edge_a.cross(edge_b).normalized();
    }

    /// Closest point on the heightmap surface to a given local-space point.
    /// Projects onto the XZ grid, clamps to bounds, samples the height.
    Eigen::Vector3<T> closestPointOnSurface(const Eigen::Vector3<T> &point) const {
        T clamped_x = std::clamp(point.x(), -size_.x() / 2, size_.x() / 2);
        T clamped_z = std::clamp(point.z(), -size_.y() / 2, size_.y() / 2);
        auto height = sampleHeight(clamped_x, clamped_z);
        if (!height) {
            height = heightmap_(0, 0);
        }
        return {clamped_x, *height, clamped_z};
    }

    void buildBounds() {
        T min_h = heightmap_.minCoeff();
        T max_h = heightmap_.maxCoeff();
        Eigen::Vector3<T> min_v(-size_.x() / 2, min_h, -size_.y() / 2);
        Eigen::Vector3<T> max_v(size_.x() / 2, max_h, size_.y() / 2);
        ShapeTrait3<T>::bounds_.template emplace<AxisAlignedBound<T, 3>>(std::move(min_v), std::move(max_v));

        Eigen::Vector3<T> center = Eigen::Vector3<T>::Zero();
        center.y() = (min_h + max_h) / 2;
        T half_diag = ((max_v - min_v) / 2).norm();
        ShapeTrait3<T>::bounds_.template emplace<SphereBound<T, 3>>(half_diag, std::move(center));
    }

private:
    Eigen::MatrixX<T> heightmap_;
    Eigen::Vector2<T> cell_size_;
    Eigen::Vector2<T> size_;
};

using HeightmapColliderf = HeightmapCollider<float>;
using HeightmapColliderd = HeightmapCollider<double>;

} // namespace geometry
} // namespace vernon

#endif
