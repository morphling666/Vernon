#ifndef GJK_H
#define GJK_H
#include "base.h"
#include <iostream>
#include <unordered_map>
#include <unordered_set>

namespace Vernon {
namespace Geometry {

struct ConvexPoints {
    int supportVertexIndex(const Eigen::Vector3d &v) {
        double max_support = std::numeric_limits<double>::lowest();
        int idx = -1;
        for (int i = 0; i < points.size(); ++i) {
            double dot_val = points[i].dot(v);
            if (dot_val > max_support) {
                max_support = dot_val;
                idx = i;
            }
        }
        return idx;
    }
    std::vector<Eigen::Vector3d> points;
};

struct CollsionResult {
    bool collide = false;
    double distance = 0;
    Eigen::Vector3d witness_a = Eigen::Vector3d::Zero();
    Eigen::Vector3d witness_b = Eigen::Vector3d::Zero();
};

// https://graphics.stanford.edu/courses/cs448b-00-winter/papers/gilbert.pdf
class GJK {
public:
    struct PairHash {
        size_t operator()(const std::pair<int, int> &p) const {
            return std::hash<int>()(p.first) ^ std::hash<int>()(p.second);
        }
    };
    struct SetHash {
        size_t operator()(const std::unordered_set<int> &p) const {
            size_t val = 0;
            for (auto &v : p) {
                val ^= std::hash<int>()(v);
            }
            return val;
        }
    };
    template <typename IteratorType, typename VertexFetchFunc>
    GJK(IteratorType convex_a_begin, IteratorType convex_a_end, IteratorType convex_b_begin, IteratorType convex_b_end,
        VertexFetchFunc &&vertex_fetch_func) {
        // fill shape a
        for (auto it = convex_a_begin; it != convex_a_end; ++it) {
            shape_a.points.emplace_back(std::forward<VertexFetchFunc>(vertex_fetch_func)(it));
        }
        // fill shape b
        for (auto it = convex_b_begin; it != convex_b_end; ++it) {
            shape_b.points.emplace_back(std::forward<VertexFetchFunc>(vertex_fetch_func)(it));
        }
    }
    std::vector<std::unordered_set<int>> allSubSet(int left, int right) {
        std::vector<std::unordered_set<int>> res;
        std::vector<int> A;
        for (int i = left; i < right; ++i) {
            A.emplace_back(i);
        }
        std::vector<std::vector<int>> all_set = subsets(A);
        std::sort(all_set.begin(), all_set.end(), [](auto a, auto b) { return a.size() < b.size(); });
        for (auto &set : all_set) {
            if (set.size()) {
                std::unordered_set<int> tmp;
                for (auto &elem : set) {
                    tmp.insert(elem);
                }
                res.emplace_back(tmp);
            }
        }
        return res;
    }
    void calcSubset(std::vector<int> &A, std::vector<std::vector<int>> &res, std::vector<int> &subset, int index) {
        // Add the current subset to the result list
        res.push_back(subset);

        // Generate subsets by recursively including and
        // excluding elements
        for (int i = index; i < A.size(); i++) {
            // Include the current element in the subset
            subset.push_back(A[i]);

            // Recursively generate subsets with the current
            // element included
            calcSubset(A, res, subset, i + 1);

            // Exclude the current element from the subset
            // (backtracking)
            subset.pop_back();
        }
    }

    std::vector<std::vector<int>> subsets(std::vector<int> &A) {
        std::vector<int> subset;
        std::vector<std::vector<int>> res;
        int index = 0;
        calcSubset(A, res, subset, index);
        return res;
    }
    std::unordered_set<int> setSubtract(const std::unordered_set<int> &a, const std::unordered_set<int> &b) {
        std::unordered_set<int> res = a;
        for (auto it = b.begin(); it != b.end(); ++it) {
            if (res.find(*it) != res.end())
                res.erase(*it);
        }
        return std::move(res);
    }
    Eigen::Vector3d minDistanceOfOrigin(std::unordered_map<int, Eigen::Vector3d> &V,
                                        std::unordered_map<int, double> &lambda);

    inline double gk(const Eigen::Vector3d &x) { return x.squaredNorm() + supportFunction(-x); }
    inline double supportFunction(const Eigen::Vector3d &v) {
        std::pair<int, int> vert_pair = supportVertexIndex(v);
        return (shape_a.points[vert_pair.first] - shape_b.points[vert_pair.second]).dot(v);
    }
    inline std::pair<int, int> supportVertexIndex(const Eigen::Vector3d &v) {
        int a = shape_a.supportVertexIndex(v);
        int b = shape_b.supportVertexIndex(-v);
        return std::pair<int, int>{a, b};
    }
    CollsionResult convexDistance();
    // EPA algorithm
    // https://graphics.stanford.edu/courses/cs468-01-fall/Papers/van-den-bergen.pdf
    CollsionResult minPenetrationDepth(const std::unordered_map<int, double> &lambda,
                                       std::unordered_map<int, Eigen::Vector3d> &V);
    bool containOrigin(std::unordered_map<int, Eigen::Vector3d> &V) {
        int size = V.size();
        Eigen::MatrixXd A(4, size);
        Eigen::VectorXd b(4);
        b << 1, 0, 0, 0;
        int idx = 0;
        for (auto it = V.begin(); it != V.end(); ++it, ++idx) {
            A(0, idx) = 1;
            A.block(1, idx, 3, 1) = it->second;
        }
        Eigen::JacobiSVD<Eigen::MatrixXd> jaco = A.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV);
        if (jaco.rank() == std::min(A.rows(), A.cols())) {
            Eigen::VectorXd lambda = jaco.solve(b);
            Eigen::VectorXd error = A * lambda - b;
            for (int i = 0; i < size; ++i) {
                if (lambda(i) < -1e-8)
                    return false;
            }
            for (int i = 0; i < 4; ++i) {
                if (std::abs(error(i)) > 1e-6)
                    return false;
            }
            return true;
        }
        return false;
    }

private:
    // shape_a.points[a] - shape_b.points[b] = K[c]
    // <{a, b}, c>
    std::unordered_map<std::pair<int, int>, int, PairHash> vertex_index;
    std::unordered_map<int, std::pair<int, int>> minkov_to_shape;
    int minkov_idx = 0;
    ConvexPoints shape_a;
    ConvexPoints shape_b;
};

} // namespace Geometry
} // namespace Vernon
#endif