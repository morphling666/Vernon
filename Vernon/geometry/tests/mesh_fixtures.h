#ifndef VERNON_GEOMETRY_TESTS_MESH_FIXTURES_H
#define VERNON_GEOMETRY_TESTS_MESH_FIXTURES_H

#include "env.h"
#include "geometry/surface_mesh/surface_mesh.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <fstream>
#include <sstream>
#include <string>

namespace vernon::geometry::fixtures {

/// \brief positions and polygons gathered for `SurfaceMesh::fromPolygons`
struct Polygons {
    std::vector<Eigen::Vector3f> positions;
    std::vector<u32> face_sizes;
    std::vector<PointIndex> corner_points;

    void addFace(const std::vector<u32> &ccw) {
        face_sizes.push_back(static_cast<u32>(ccw.size()));
        for (const u32 point : ccw) {
            corner_points.emplace_back(point);
        }
    }

    SurfaceMesh build() && {
        return SurfaceMesh::fromPolygons(std::move(positions), face_sizes, corner_points).expect("fixture polygons");
    }
};

/// \brief (cells + 1)^2 points on [0, size]^2 in the z = 0 plane, two ccw triangles per cell; cells listed in
/// `holes` (as row * cells + column) are left out
inline SurfaceMesh grid(u32 cells, f32 size = 1.0F, const std::vector<u32> &holes = {}) {
    Polygons mesh;
    for (u32 row = 0; row <= cells; ++row) {
        for (u32 column = 0; column <= cells; ++column) {
            mesh.positions.emplace_back(size * static_cast<f32>(column) / static_cast<f32>(cells),
                                        size * static_cast<f32>(row) / static_cast<f32>(cells), 0.0F);
        }
    }
    auto at = [cells](u32 row, u32 column) { return (row * (cells + 1)) + column; };
    for (u32 row = 0; row < cells; ++row) {
        for (u32 column = 0; column < cells; ++column) {
            if (std::find(holes.begin(), holes.end(), (row * cells) + column) != holes.end()) {
                continue;
            }
            mesh.addFace({at(row, column), at(row, column + 1), at(row + 1, column + 1)});
            mesh.addFace({at(row, column), at(row + 1, column + 1), at(row + 1, column)});
        }
    }
    return std::move(mesh).build();
}

/// \brief closed unit cube [0, 1]^3 of six outward-facing quads
inline SurfaceMesh cube() {
    Polygons mesh;
    for (u32 corner = 0; corner < 8; ++corner) {
        mesh.positions.emplace_back(static_cast<f32>(corner & 1U), static_cast<f32>((corner >> 1U) & 1U),
                                    static_cast<f32>((corner >> 2U) & 1U));
    }
    for (const std::vector<u32> &quad : std::vector<std::vector<u32>>{
             {0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}}) {
        mesh.addFace(quad);
    }
    return std::move(mesh).build();
}

/// \brief positions and polygons of an OBJ file under assets/tests/models/obj/; other records are ignored
inline SurfaceMesh loadTestObj(const std::string &relative_path) {
    std::ifstream file(vernon_base_dir + "assets/tests/models/obj/" + relative_path);
    EXPECT_TRUE(file.is_open()) << relative_path;
    Polygons mesh;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream record(line);
        std::string kind;
        record >> kind;
        if (kind == "v") {
            Eigen::Vector3f position;
            record >> position.x() >> position.y() >> position.z();
            mesh.positions.push_back(position);
        } else if (kind == "f") {
            std::vector<u32> corners;
            std::string corner;
            while (record >> corner) {
                corners.push_back(static_cast<u32>(std::stoul(corner.substr(0, corner.find('/')))) - 1U);
            }
            mesh.addFace(corners);
        }
    }
    return std::move(mesh).build();
}

} // namespace vernon::geometry::fixtures

#endif
