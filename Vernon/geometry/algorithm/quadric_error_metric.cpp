#include "quadric_error_metric.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>

namespace vernon::geometry {

QuadricErrorMetric::QuadricErrorMetric(SurfaceMesh &mesh, f32 aggregation_threshold)
    : mesh_(mesh), aggregation_threshold_(aggregation_threshold) {
    initQuadrics();
    buildValidPairs();
}

void QuadricErrorMetric::simplify(int num_contractions) {
    for (int i = 0; i < num_contractions; ++i) {
        if (!contractMinCostPair()) {
            break;
        }
    }
}

void QuadricErrorMetric::simplifyToFaceCount(usize target_face_count) {
    while (mesh_.faceCount() > target_face_count) {
        if (!contractMinCostPair()) {
            break;
        }
    }
}

void QuadricErrorMetric::simplifyToError(f32 max_error) {
    while (!heap_.empty() && heap_.begin()->first <= max_error) {
        if (!contractMinCostPair()) {
            break;
        }
    }
}

u64 QuadricErrorMetric::pairKey(PointIndex a, PointIndex b) {
    u64 low = std::min(a.value, b.value);
    u64 high = std::max(a.value, b.value);
    return low << 32 | high;
}

void QuadricErrorMetric::initQuadrics() {
    const auto &positions = mesh_.positions();
    quadrics_.assign(mesh_.pointCount(), Eigen::Matrix4f::Zero());
    partners_.assign(mesh_.pointCount(), {});
    for (FaceIndex face : mesh_.faces()) {
        Eigen::Vector3f normal = mesh_.faceNormal(face);
        if (normal.squaredNorm() == 0.0f) {
            continue;
        }
        normal.normalize();
        const Eigen::Vector3f &anchor = positions[mesh_.cornerPoint(mesh_.faceFirst(face)).value];
        Eigen::Vector4f plane(normal.x(), normal.y(), normal.z(), -normal.dot(anchor));
        Eigen::Matrix4f fundamental = plane * plane.transpose();
        for (PointIndex point : mesh_.facePoints(face)) {
            quadrics_[point.value] += fundamental;
        }
    }
}

void QuadricErrorMetric::buildValidPairs() {
    for (EdgeIndex edge : mesh_.edges()) {
        const auto &ends = mesh_.edgePoints(edge);
        insertPair(ends[0], ends[1]);
    }
    if (aggregation_threshold_ <= 0) {
        return;
    }
    const auto &positions = mesh_.positions();
    const IndexSpan<PointIndex> vertices = mesh_.points();
    for (usize i = 0; i < vertices.size(); ++i) {
        for (usize j = i + 1; j < vertices.size(); ++j) {
            if ((positions[vertices[i].value] - positions[vertices[j].value]).norm() <= aggregation_threshold_) {
                insertPair(vertices[i], vertices[j]);
            }
        }
    }
}

QuadricErrorMetric::Pair QuadricErrorMetric::evaluatePair(PointIndex keep, PointIndex kill) const {
    const auto &positions = mesh_.positions();
    Eigen::Matrix4f quadric = quadrics_[keep.value] + quadrics_[kill.value];

    Eigen::Matrix4f gradient = quadric;
    gradient.row(3) = Eigen::RowVector4f(0.0f, 0.0f, 0.0f, 1.0f);
    Eigen::Vector4f best = positions[keep.value].homogeneous();
    if (std::abs(gradient.determinant()) > 1e-10f) {
        best = gradient.householderQr().solve(Eigen::Vector4f(0.0f, 0.0f, 0.0f, 1.0f));
    } else {
        // A singular quadric has no unique minimizer, so pick the cheapest of the endpoints and the midpoint.
        const Eigen::Vector3f &a = positions[keep.value];
        const Eigen::Vector3f &b = positions[kill.value];
        f32 best_cost = std::numeric_limits<f32>::max();
        for (const Eigen::Vector3f &candidate : {a, b, Eigen::Vector3f((a + b) * 0.5f)}) {
            Eigen::Vector4f homogeneous = candidate.homogeneous();
            f32 cost = homogeneous.dot(quadric * homogeneous);
            if (cost < best_cost) {
                best_cost = cost;
                best = homogeneous;
            }
        }
    }
    return Pair{keep, kill, best.head<3>(), std::max(best.dot(quadric * best), 0.0f)};
}

void QuadricErrorMetric::insertPair(PointIndex keep, PointIndex kill) {
    u64 key = pairKey(keep, kill);
    if (pairs_.count(key)) {
        return;
    }
    Pair pair = evaluatePair(keep, kill);
    heap_.emplace(pair.error, key);
    pairs_.emplace(key, pair);
    partners_[keep.value].insert(kill.value);
    partners_[kill.value].insert(keep.value);
}

void QuadricErrorMetric::erasePair(u64 key) {
    auto iter = pairs_.find(key);
    if (iter == pairs_.end()) {
        return;
    }
    const Pair &pair = iter->second;
    heap_.erase({pair.error, key});
    partners_[pair.keep.value].erase(pair.kill.value);
    partners_[pair.kill.value].erase(pair.keep.value);
    pairs_.erase(iter);
}

void QuadricErrorMetric::renamePoint(PointIndex from, PointIndex to) {
    for (const u32 partner : partners_[from.value]) {
        const u64 old_key = pairKey(from, PointIndex(partner));
        auto iter = pairs_.find(old_key);
        Pair pair = iter->second;
        heap_.erase({pair.error, old_key});
        pairs_.erase(iter);
        pair.keep = pair.keep == from ? to : pair.keep;
        pair.kill = pair.kill == from ? to : pair.kill;
        const u64 new_key = pairKey(to, PointIndex(partner));
        heap_.emplace(pair.error, new_key);
        pairs_.emplace(new_key, pair);
        partners_[partner].erase(from.value);
        partners_[partner].insert(to.value);
    }
}

bool QuadricErrorMetric::contractMinCostPair() {
    if (heap_.empty()) {
        return false;
    }
    const Pair pair = pairs_.at(heap_.begin()->second);

    // Every pair of either endpoint becomes a pair of the kept vertex and is re-evaluated with the summed quadric.
    std::unordered_set<u32> partners = partners_[pair.keep.value];
    partners.insert(partners_[pair.kill.value].begin(), partners_[pair.kill.value].end());
    for (u32 partner : partners) {
        erasePair(pairKey(pair.keep, PointIndex(partner)));
        erasePair(pairKey(pair.kill, PointIndex(partner)));
    }
    partners.erase(pair.keep.value);
    partners.erase(pair.kill.value);
    quadrics_[pair.keep.value] += quadrics_[pair.kill.value];

    const ElementMoves moves = mesh_.mergePoints(pair.keep, pair.kill).expect("paired points are distinct");
    for (const SlotMove<PointIndex> &move : moves.points) {
        if (move.removed != move.moved_from) {
            renamePoint(move.moved_from, move.removed);
        }
    }
    applyMoves(quadrics_, moves.points);
    applyMoves(partners_, moves.points);
    const PointIndex keep = moves.follow(pair.keep);
    mesh_.attributes().set(attributes::position, keep.value, pair.position).expect("the kept point exists");

    std::unordered_set<u32> neighbors;
    for (const u32 partner : partners) {
        neighbors.insert(moves.follow(PointIndex(partner)).value);
    }
    const RadialEdgeAdjacency adjacency = mesh_.radialEdgeAdjacency().unwrap();
    for (const EdgeIndex edge : adjacency.pointEdges(keep)) {
        neighbors.insert(mesh_.otherPoint(edge, keep).value);
    }
    for (const u32 neighbor : neighbors) {
        insertPair(keep, PointIndex(neighbor));
    }
    return true;
}

} // namespace vernon::geometry
