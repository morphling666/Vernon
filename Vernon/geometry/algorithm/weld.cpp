#include "weld.h"

#include <array>
#include <cmath>
#include <map>

namespace vernon::geometry {

std::vector<AttributeKey> Weld::reads() const { return {attributes::position.key()}; }

Result<Unit, std::string> Weld::run(SurfaceMesh &mesh) const {
    if (!(distance_ >= 0.0F)) {
        return Err(std::string("Weld distance must be non-negative"));
    }
    // Cells as wide as the weld distance: a point's candidates lie in its own and the 26 surrounding cells.
    const f32 cell = distance_ > 0.0F ? distance_ : 1.0F;
    using Cell = std::array<i64, 3>;
    std::map<Cell, std::vector<PointIndex>> kept;
    auto cellOf = [cell](const Eigen::Vector3f &position) {
        return Cell{static_cast<i64>(std::floor(position.x() / cell)),
                    static_cast<i64>(std::floor(position.y() / cell)),
                    static_cast<i64>(std::floor(position.z() / cell))};
    };

    const auto &positions = mesh.positions();
    std::vector<PointIndex> target(mesh.pointCount());
    for (const PointIndex point : mesh.points()) {
        const Eigen::Vector3f &position = positions[point.value];
        const Cell home = cellOf(position);
        Option<PointIndex> found_target;
        for (i64 dx = -1; dx <= 1; ++dx) {
            for (i64 dy = -1; dy <= 1; ++dy) {
                for (i64 dz = -1; dz <= 1; ++dz) {
                    auto found = kept.find({home[0] + dx, home[1] + dy, home[2] + dz});
                    if (found == kept.end()) {
                        continue;
                    }
                    for (const PointIndex candidate : found->second) {
                        if ((found_target && found_target.unwrap() < candidate) ||
                            (positions[candidate.value] - position).norm() > distance_ ||
                            !mesh.attributes().elementsEqual(AttributeDomain::Point, candidate.value, point.value,
                                                             attributes::position.name)) {
                            continue;
                        }
                        found_target = candidate;
                    }
                }
            }
        }
        if (found_target) {
            target[point.value] = found_target.unwrap();
        } else {
            target[point.value] = point;
            kept[home].push_back(point);
        }
    }
    auto remapped = mesh.remapPoints(target);
    if (!remapped) {
        return Err(std::move(remapped).unwrap_err());
    }
    return Ok(unit);
}

} // namespace vernon::geometry
