#ifndef GEOMETRY_BASE_H
#define GEOMETRY_BASE_H
#include <eigen3/Eigen/Eigen>

namespace Vernon {
namespace Geometry {
// compute tan(<abc)
template <typename T> T cotangent(const Eigen::Vector3<T> &a, const Eigen::Vector3<T> &b, const Eigen::Vector3<T> &c) {
    Eigen::Vector3<T> e1 = a - b;
    Eigen::Vector3<T> e2 = c - b;
    T cosine = e1.dot(e2) / (e1.norm() * e2.norm());
    return cosine / std::sqrt(1 - cosine * cosine);
}
// compute n side convex polygon baycentric
// p = w0*q0 + ... + wn * qn
template <typename T>
Eigen::VectorX<T> computeBaycentric(const std::vector<Eigen::Vector3<T>> &polygon_vertex, const Eigen::Vector3<T> &p) {
    int n = polygon_vertex.size();
    Eigen::VectorX<T> weight(n);
    T sum = 0;
    for (int i = 0; i < n; ++i) {
        int prev_idx = (i + n - 1) % n;
        int next_idx = (i + 1) % n;
        weight(i) = (cotangent(p, polygon_vertex[i], polygon_vertex[prev_idx]) +
                     cotangent(p, polygon_vertex[i], polygon_vertex[next_idx])) /
                    (p - polygon_vertex[i]).squareNorm();
        sum += weight(i);
    }
    return weight / sum;
}
// judge whether a point in n side convex polygon
// w0,w1, ...,wn-1 > 0, wn < 1
template <typename T>
bool isInPolygon(const std::vector<Eigen::Vector3<T>> &polygon_vertex, const Eigen::Vector3<T> &p) {
    Eigen::VectorX<T> weight = computeBaycentric(polygon_vertex, p);
    for (int i = 0; i < weight.size(); ++i) {
        if (weight(i) < 0)
            return false;
    }
    return true;
}

} // namespace Geometry
} // namespace Vernon
#endif