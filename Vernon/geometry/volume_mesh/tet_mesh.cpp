#include "geometry/volume_mesh/tet_mesh.h"

#include "geometry/common/closest_point.hpp"

#include <algorithm>
#include <limits>
#include <map>

namespace vernon::geometry {
namespace {

using FaceKey = std::array<u32, 3>;

FaceKey sortedFace(const std::array<u32, 4> &tet, u32 corner) {
    FaceKey key{};
    for (usize k = 0; k < 3; ++k) {
        key[k] = tet[TetMesh::face_corners[corner][k]];
    }
    std::sort(key.begin(), key.end());
    return key;
}

f64 signedVolume(const Eigen::Vector3d &a, const Eigen::Vector3d &b, const Eigen::Vector3d &c,
                 const Eigen::Vector3d &d) {
    return (b - a).dot((c - a).cross(d - a)) / 6.0;
}

AxisAlignedBound3d tetBound(const std::vector<Eigen::Vector3d> &positions, const std::array<u32, 4> &tet) {
    Eigen::Vector3d low = positions[tet[0]];
    Eigen::Vector3d high = low;
    for (usize k = 1; k < 4; ++k) {
        low = low.cwiseMin(positions[tet[k]]);
        high = high.cwiseMax(positions[tet[k]]);
    }
    return AxisAlignedBound3d(low, high);
}

} // namespace

Result<TetMesh, std::string> TetMesh::create(std::vector<Eigen::Vector3d> positions,
                                             std::vector<std::array<u32, 4>> tets) {
    auto data = std::make_shared<Data>();
    data->positions = std::move(positions);
    data->tets = std::move(tets);
    const std::vector<Eigen::Vector3d> &p = data->positions;
    for (usize t = 0; t < data->tets.size(); ++t) {
        const std::array<u32, 4> &tet = data->tets[t];
        for (usize k = 0; k < 4; ++k) {
            if (tet[k] >= p.size()) {
                return Err("tet " + std::to_string(t) + " names a point that does not exist");
            }
            for (usize j = 0; j < k; ++j) {
                if (tet[j] == tet[k]) {
                    return Err("tet " + std::to_string(t) + " repeats a corner");
                }
            }
        }
        if (!(signedVolume(p[tet[0]], p[tet[1]], p[tet[2]], p[tet[3]]) > 0.0)) {
            return Err("tet " + std::to_string(t) + " is inverted or flat");
        }
    }
    std::map<FaceKey, std::vector<std::pair<u32, u32>>> faces;
    for (u32 t = 0; t < data->tets.size(); ++t) {
        for (u32 corner = 0; corner < 4; ++corner) {
            faces[sortedFace(data->tets[t], corner)].emplace_back(t, corner);
        }
    }
    data->neighbors.assign(data->tets.size(), {-1, -1, -1, -1});
    for (const auto &[key, sides] : faces) {
        if (sides.size() > 2) {
            return Err("a face of points " + std::to_string(key[0]) + ", " + std::to_string(key[1]) + ", " +
                       std::to_string(key[2]) + " joins more than two tets");
        }
        if (sides.size() == 2) {
            data->neighbors[sides[0].first][sides[0].second] = static_cast<i32>(sides[1].first);
            data->neighbors[sides[1].first][sides[1].second] = static_cast<i32>(sides[0].first);
        }
    }
    std::vector<u8> on_boundary(p.size(), 0);
    for (u32 t = 0; t < data->tets.size(); ++t) {
        for (u32 corner = 0; corner < 4; ++corner) {
            if (data->neighbors[t][corner] >= 0) {
                continue;
            }
            FaceKey face{};
            for (usize k = 0; k < 3; ++k) {
                face[k] = data->tets[t][face_corners[corner][k]];
                on_boundary[face[k]] = 1;
            }
            data->boundary_faces.push_back(face);
            data->boundary_tets.push_back(t);
        }
    }
    for (u32 point = 0; point < p.size(); ++point) {
        if (on_boundary[point] != 0) {
            data->boundary_points.push_back(point);
        }
    }
    std::vector<AxisAlignedBound3d> bounds;
    bounds.reserve(data->tets.size());
    for (const std::array<u32, 4> &tet : data->tets) {
        bounds.push_back(tetBound(p, tet));
    }
    data->tree = BoundTree3d(bounds);
    return Ok(TetMesh(std::move(data)));
}

f64 TetMesh::volume(u32 tet) const {
    const std::array<u32, 4> &t = data_->tets[tet];
    const std::vector<Eigen::Vector3d> &p = data_->positions;
    return signedVolume(p[t[0]], p[t[1]], p[t[2]], p[t[3]]);
}

Eigen::Vector4d TetMesh::weights(u32 tet, const Eigen::Vector3d &point) const {
    const std::array<u32, 4> &t = data_->tets[tet];
    const std::vector<Eigen::Vector3d> &p = data_->positions;
    Eigen::Matrix3d edges;
    edges << p[t[1]] - p[t[0]], p[t[2]] - p[t[0]], p[t[3]] - p[t[0]];
    const Eigen::Vector3d tail = edges.inverse() * (point - p[t[0]]);
    return {1.0 - tail.sum(), tail.x(), tail.y(), tail.z()};
}

Option<TetLocation> TetMesh::locate(const Eigen::Vector3d &point, f64 tolerance) const {
    Option<TetLocation> found;
    data_->tree.query(AxisAlignedBound3d(point, point), [&](u32 tet) {
        if (found && found->tet < tet) {
            return;
        }
        const Eigen::Vector4d w = weights(tet, point);
        if (w.minCoeff() >= -tolerance) {
            found = TetLocation{tet, w};
        }
    });
    return found;
}

TetLocation TetMesh::nearest(const Eigen::Vector3d &point) const {
    if (auto inside = locate(point)) {
        return *inside;
    }
    const std::vector<Eigen::Vector3d> &p = data_->positions;
    u32 best = 0;
    f64 best_distance = std::numeric_limits<f64>::infinity();
    data_->tree.nearest(point, [&](u32 tet) {
        f64 distance = std::numeric_limits<f64>::infinity();
        for (const std::array<u32, 3> &face : face_corners) {
            const std::array<u32, 4> &t = data_->tets[tet];
            const Eigen::Vector3d closest = closestPointOnTriangle(point, p[t[face[0]]], p[t[face[1]]], p[t[face[2]]]);
            distance = std::min(distance, (closest - point).squaredNorm());
        }
        if (distance < best_distance || (distance == best_distance && tet < best)) {
            best_distance = distance;
            best = tet;
        }
        return distance;
    });
    return TetLocation{best, weights(best, point)};
}

TetLocation TetMesh::enclosing(const Eigen::Vector3d &point) const {
    TetLocation best;
    f64 best_least = -std::numeric_limits<f64>::infinity();
    const auto consider = [&](u32 tet) {
        const Eigen::Vector4d w = weights(tet, point);
        const f64 least = w.minCoeff();
        if (least > best_least || (least == best_least && tet < best.tet)) {
            best_least = least;
            best = TetLocation{tet, w};
        }
    };
    data_->tree.query(AxisAlignedBound3d(point, point), consider);
    // A tet whose bound misses the point has a negative weight there, so it can only win when no tet holds the point.
    if (!(best_least >= 0.0)) {
        for (u32 tet = 0; tet < data_->tets.size(); ++tet) {
            consider(tet);
        }
    }
    return best;
}

Result<Unit, std::string> TetMesh::validate() const {
    const Data &d = *data_;
    if (d.neighbors.size() != d.tets.size()) {
        return Err(std::string("a tet mesh's neighbors do not span its tets"));
    }
    std::map<FaceKey, usize> unshared;
    for (u32 t = 0; t < d.tets.size(); ++t) {
        const std::array<u32, 4> &tet = d.tets[t];
        for (usize k = 0; k < 4; ++k) {
            if (tet[k] >= d.positions.size() || std::count(tet.begin(), tet.end(), tet[k]) != 1) {
                return Err("tet " + std::to_string(t) + "'s corners are out of range or repeated");
            }
        }
        if (!(volume(t) > 0.0)) {
            return Err("tet " + std::to_string(t) + " is inverted or flat");
        }
        for (u32 corner = 0; corner < 4; ++corner) {
            const i32 across = d.neighbors[t][corner];
            if (across < 0) {
                unshared.emplace(sortedFace(tet, corner), 0);
                continue;
            }
            if (static_cast<usize>(across) >= d.tets.size() || across == static_cast<i32>(t)) {
                return Err("tet " + std::to_string(t) + " has a neighbor that does not exist");
            }
            const std::array<i32, 4> &back = d.neighbors[static_cast<usize>(across)];
            const auto there = std::find(back.begin(), back.end(), static_cast<i32>(t));
            if (there == back.end() || sortedFace(d.tets[static_cast<usize>(across)],
                                                  static_cast<u32>(there - back.begin())) != sortedFace(tet, corner)) {
                return Err("tets " + std::to_string(t) + " and " + std::to_string(across) +
                           " do not name each other across one face");
            }
            // Positive tets on either side of a face wind it opposite ways, so their far corners lie on opposite sides.
            const u32 far = tet[corner];
            const u32 other_far = d.tets[static_cast<usize>(across)][static_cast<usize>(there - back.begin())];
            const std::array<u32, 3> &f = face_corners[corner];
            const Eigen::Vector3d &a = d.positions[tet[f[0]]];
            const Eigen::Vector3d normal = (d.positions[tet[f[1]]] - a).cross(d.positions[tet[f[2]]] - a);
            if (!(normal.dot(d.positions[far] - a) < 0.0 && normal.dot(d.positions[other_far] - a) > 0.0)) {
                return Err("tets " + std::to_string(t) + " and " + std::to_string(across) +
                           " overlap across their face");
            }
        }
    }
    if (d.boundary_faces.size() != unshared.size() || d.boundary_tets.size() != unshared.size()) {
        return Err(std::string("a tet mesh's boundary is not its unshared faces"));
    }
    for (usize f = 0; f < d.boundary_faces.size(); ++f) {
        FaceKey key = d.boundary_faces[f];
        std::sort(key.begin(), key.end());
        const auto at = unshared.find(key);
        if (at == unshared.end() || at->second++ != 0 || d.boundary_tets[f] >= d.tets.size()) {
            return Err("boundary face " + std::to_string(f) + " is not an unshared face listed once");
        }
    }
    if (d.tree.size() != d.tets.size()) {
        return Err(std::string("a tet mesh's tree does not hold every tet"));
    }
    for (u32 t = 0; t < d.tets.size(); ++t) {
        if (d.tree.bound(t) != tetBound(d.positions, d.tets[t])) {
            return Err("a tet mesh's tree bounds tet " + std::to_string(t) + " wrongly");
        }
    }
    return d.tree.validate();
}

} // namespace vernon::geometry
