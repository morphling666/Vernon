#ifndef GJK_H
#define GJK_H
#include "base.h"
#include <iostream>
#include <unordered_map>
#include <unordered_set>

namespace Vernon {
namespace Geometry {

struct Convex {
    int supportVertexIndex(const Eigen::Vector3f &v) {
        float max_support = -std::numeric_limits<float>::max();
        int idx = -1;
        for (int i = 0; i < points.size(); ++i) {
            float dot_val = points[i].dot(v);
            if (dot_val > max_support) {
                max_support = dot_val;
                idx = i;
            }
        }
        return idx;
    }
    std::vector<Eigen::Vector3f> points;
};

struct GJKResult {
    bool collide = false;
    float distance = 0;
    Eigen::Vector3f witness_a = Eigen::Vector3f::Zero();
    Eigen::Vector3f witness_b = Eigen::Vector3f::Zero();
};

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
    GJK(const Convex &a, const Convex &b) : shape_a(a), shape_b(b) {}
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
    Eigen::Vector3f minDistanceOfOrigin(std::unordered_map<int, Eigen::Vector3f> &V,
                                        std::unordered_map<int, float> &lambda) {
        std::vector<int> Y;
        for (auto it = V.begin(); it != V.end(); ++it) {
            Y.emplace_back(it->first);
        }
        std::unordered_map<int, std::unordered_map<std::unordered_set<int>, float, SetHash>> delta;
        std::vector<std::unordered_set<int>> sub_sets = allSubSet(0, Y.size());

        for (int i = 0; i < Y.size(); ++i) {
            std::unordered_set<int> tmp;
            tmp.insert(i);
            delta[i][tmp] = 1;
            // delta[-1][tmp] = 1;
        }
        for (int s = 0; s < sub_sets.size(); ++s) {
            std::unordered_set<int> Ys = sub_sets[s];
            std::unordered_set<int> complement = setSubtract(sub_sets.back(), Ys);
            for (auto j_it = complement.begin(); j_it != complement.end(); ++j_it) {
                int j = *j_it;
                std::unordered_set<int> new_Ys(Ys);
                new_Ys.insert(j);
                delta[j][new_Ys] = 0;
                int k = *Ys.begin();
                for (auto i_it = Ys.begin(); i_it != Ys.end(); ++i_it) {
                    int i = *i_it;
                    delta[j][new_Ys] += delta[i][Ys] * (V[Y[i]].dot(V[Y[k]]) - V[Y[i]].dot(V[Y[j]]));
                }
            }
            bool affine_independent = true;
            delta[-1][Ys] = 0;
            for (auto it = Ys.begin(); it != Ys.end(); ++it) {
                affine_independent &= (delta[*it][Ys] > 0);
                std::cout << "i=" << *it << ",delta_i_(Ys)=" << delta[*it][Ys] << std::endl;
                delta[-1][Ys] += delta[*it][Ys];
            }
            affine_independent &= (delta[-1][Ys] > 0);
            std::cout << "delta(Ys)=" << delta[-1][Ys] << std::endl;
            for (auto it = complement.begin(); it != complement.end(); ++it) {
                std::unordered_set<int> new_Ys(Ys);
                new_Ys.insert(*it);
                std::cout << "i=" << *it << ",delta_i_(new_Ys)=" << delta[*it][new_Ys] << std::endl;
                affine_independent &= (delta[*it][new_Ys] <= 0);
            }
            if (affine_independent) {
                Eigen::Vector3f tmp(0, 0, 0);
                for (auto it = Ys.begin(); it != Ys.end(); ++it) {
                    lambda[Y[*it]] = delta[*it][Ys] / delta[-1][Ys];
                    tmp += lambda[Y[*it]] * V[Y[*it]];
                    std::cout << "lambda:" << *it << ", " << lambda[Y[*it]] << std::endl;
                }
                return tmp;
            }
        }
        throw std::runtime_error("not find convex");
        return Eigen::Vector3f::Zero();
    }

    inline float gk(const Eigen::Vector3f &x) { return x.squaredNorm() + supportFunction(-x); }
    inline float supportFunction(const Eigen::Vector3f &v) {
        std::pair<int, int> vert_pair = supportVertexIndex(v);
        return (shape_a.points[vert_pair.first] - shape_b.points[vert_pair.second]).dot(v);
    }
    inline std::pair<int, int> supportVertexIndex(const Eigen::Vector3f &v) {
        int a = shape_a.supportVertexIndex(v);
        int b = shape_b.supportVertexIndex(-v);
        return std::pair<int, int>{a, b};
    }
    GJKResult convexDistance() {
        GJKResult result;
        std::pair<int, int> witness = supportVertexIndex(Eigen::Vector3f(1, 0, 0));
        vertex_index[witness] = minkov_idx++;
        minkov_to_shape[minkov_idx - 1] = witness;
        std::unordered_map<int, Eigen::Vector3f> V;
        V[0] = shape_a.points[witness.first] - shape_b.points[witness.second];
        int k = 0;
        if (V[0].norm() < 1e-6)
            result.collide = true;
        std::unordered_map<int, float> lambda;
        Eigen::Vector3f vk = minDistanceOfOrigin(V, lambda);
        while (std::abs(gk(vk)) > 1e-6) {
            std::cout << "vk=" << vk << ",gk=" << std::abs(gk(vk)) << std::endl;
            std::pair<int, int> tmp = supportVertexIndex(-vk);
            if (!vertex_index.count(tmp)) {
                vertex_index[tmp] = minkov_idx++;
                minkov_to_shape[minkov_idx - 1] = tmp;
            }
            int cur_idx = vertex_index[tmp];
            std::unordered_map<int, Eigen::Vector3f> V_hat;
            for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                V_hat[it->first] = V[it->first];
            }
            V = V_hat;
            if (!V.count(cur_idx)) {
                Eigen::Vector3f new_point = shape_a.points[tmp.first] - shape_b.points[tmp.second];
                V.insert(std::pair<int, Eigen::Vector3f>{cur_idx, new_point});
            }
            if (containOrigin(V)) {
                result.collide = true;
            }
            lambda.clear();
            vk = minDistanceOfOrigin(V, lambda);
        }
        result.distance = vk.norm();
        for (auto it = lambda.begin(); it != lambda.end(); ++it) {
            int a = minkov_to_shape[it->first].first;
            int b = minkov_to_shape[it->first].second;
            result.witness_a += it->second * shape_a.points[a];
            result.witness_b += it->second * shape_b.points[b];
        }
        if (result.collide && lambda.size() > 1) {
            // calculate penetration depth
            int simplex_size = lambda.size();
            if (simplex_size == 2) {
                // segment
                std::cout << "on segment" << std::endl;
                float dist = std::numeric_limits<float>::max();
                int vid = -1;
                for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                    if (V[it->first].norm() < dist) {
                        dist = V[it->first].norm();
                        vid = it->first;
                    }
                }
                int a = minkov_to_shape[vid].first;
                int b = minkov_to_shape[vid].second;
                result.distance = -dist;
                result.witness_a = shape_a.points[a];
                result.witness_b = shape_b.points[b];
            } else if (simplex_size == 3) {
                // triangle
                std::cout << "on triangle" << std::endl;
                int v_size = 3;
                Eigen::MatrixXf vert(3, v_size);
                std::vector<int> global_id_vector;
                int idx = 0;
                for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                    vert.block(0, idx++, 3, 1) = V[it->first];
                    global_id_vector.emplace_back(it->first);
                }
                Eigen::Vector3f e1 = vert.block(0, 1, 3, 1) - vert.block(0, 0, 3, 1);
                Eigen::Vector3f e2 = vert.block(0, 2, 3, 1) - vert.block(0, 0, 3, 1);
                Eigen::Vector3f dir = e1.cross(e2);
                std::pair<int, int> witness = supportVertexIndex(dir);
                if (!vertex_index.count(witness)) {
                    vertex_index[witness] = minkov_idx++;
                    minkov_to_shape[minkov_idx - 1] = witness;
                    global_id_vector.emplace_back(minkov_idx - 1);
                    ++v_size;
                    vert.resize(3, v_size);
                    vert.block(0, idx++, 3, 1) = shape_a.points[witness.first] - shape_b.points[witness.second];
                }
                witness = supportVertexIndex(-dir);
                if (!vertex_index.count(witness)) {
                    vertex_index[witness] = minkov_idx++;
                    minkov_to_shape[minkov_idx - 1] = witness;
                    global_id_vector.emplace_back(minkov_idx - 1);
                    ++v_size;
                    vert.resize(3, v_size);
                    vert.block(0, idx++, 3, 1) = shape_a.points[witness.first] - shape_b.points[witness.second];
                }
                if (v_size == 3) {
                    float dist = std::numeric_limits<float>::max();
                    int vid = -1;
                    for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                        if (V[it->first].norm() < dist) {
                            dist = V[it->first].norm();
                            vid = it->first;
                        }
                    }
                    int a = minkov_to_shape[vid].first;
                    int b = minkov_to_shape[vid].second;
                    result.distance = -dist;
                    result.witness_a = shape_a.points[a];
                    result.witness_b = shape_b.points[b];
                } else {
                    Eigen::Vector3f prev_closest(0, 0, 0);
                    while (1) {
                        Eigen::MatrixXf A(v_size, v_size);
                        Eigen::VectorXf b(v_size);
                        b.setZero();
                        b(0) = 1;
                        A.block(0, 0, 1, v_size).setOnes();
                        for (int i = 1; i < v_size; ++i) {
                            Eigen::Vector3f wi_minus_w0 = vert.block(0, i, 3, 1) - vert.block(0, 0, 3, 1);
                            for (int j = 0; j < v_size; ++j) {
                                Eigen::Vector3f wj = vert.block(0, j, 3, 1);
                                A(i, j) = wj.dot(wi_minus_w0);
                            }
                        }
                        Eigen::VectorXf lam = A.inverse() * b;
                        Eigen::Vector3f closest = vert * lam;
                        if ((closest - prev_closest).norm() < 1e-6 || closest.norm() < 1e-6) {
                            result.distance = -closest.norm();
                            result.witness_a.setZero();
                            result.witness_b.setZero();
                            for (int i = 0; i < lam.size(); ++i) {
                                std::pair<int, int> tmp = minkov_to_shape[global_id_vector[i]];
                                result.witness_a += lam(i) * shape_a.points[tmp.first];
                                result.witness_b += lam(i) * shape_b.points[tmp.second];
                            }
                            break;
                        }
                        prev_closest = closest;
                        std::pair<int, int> witness = supportVertexIndex(closest);
                        if (!vertex_index.count(witness)) {
                            vertex_index[witness] = minkov_idx++;
                            minkov_to_shape[minkov_idx - 1] = witness;
                            global_id_vector.emplace_back(minkov_idx - 1);
                            ++v_size;
                            vert.resize(3, v_size);
                            vert.block(0, idx++, 3, 1) = shape_a.points[witness.first] - shape_b.points[witness.second];
                        }
                    }
                }
            }
        }
        return result;
    }
    bool containOrigin(std::unordered_map<int, Eigen::Vector3f> &V) {
        int size = V.size();
        Eigen::MatrixXf A(4, size);
        Eigen::VectorXf b(4);
        b << 1, 0, 0, 0;
        int i = 0;
        for (auto it = V.begin(); it != V.end(); ++it, ++i) {
            A(0, i) = 1;
            A.block(1, i, 3, 1) = it->second;
        }
        Eigen::JacobiSVD<Eigen::MatrixXf> jaco = A.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV);
        Eigen::VectorXf lambda = jaco.solve(b);
        if (jaco.rank() == std::min(A.rows(), A.cols())) {
            Eigen::VectorXf error = A * lambda - b;
            for (int i = 0; i < size; ++i) {
                if (lambda(i) < -1e-6 || std::abs(error(i)) > 1e-6)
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
    Convex shape_a;
    Convex shape_b;
};

} // namespace Geometry
} // namespace Vernon
#endif