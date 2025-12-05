#ifndef VERNON_GEOMETRY_CONVEX_COLLISION
#define VERNON_GEOMETRY_CONVEX_COLLISION

#include "base.h"
#include "geometry/common/common.hpp"
#include "utils/option.hpp"
#include "utils/utils.h"
#include <cstddef>
#include <functional>
#include <iostream>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon::geometry {

template <int DIM> struct ConvexInfo {
    // helper functions of simplex
    bool isAnalyticShape() const { return !vertex_ids.has_value(); }

    Eigen::Vector<double, DIM> witness_pos{Eigen::Vector<double, DIM>::Zero()};
    // If it is analytic shape(box/sphere/capsule and etc), it will be nullopt,
    // otherwise it stores vertex ids, Vertex -> {v1}, Edge -> {v1, v2} id, Face -> {v1, v2, v3}
    Option<std::unordered_set<int>> vertex_ids;
};

template <int DIM> struct ConvexCollisionResult {
    bool collide{false};
    double distance{0};
    ConvexInfo<DIM> info_a;
    ConvexInfo<DIM> info_b;
};
template <int DIM> class ConvexCollision {
    struct SetHash {
        // Customize hash to promise hash value will be same when element is same
        size_t operator()(const std::unordered_set<int> &p) const {
            size_t seed = 0;
            std::hash<int> hasher;
            for (const auto &v : p) {
                seed ^= hasher(v);
            }
            return seed;
        }
    };
    /// \brief vk(affine Y) = \sum{lambda[i] * V[Y[i]]}
    /// delta[-1][Ys] = \sum_{i \in Is}{delta[i][Ys]}
    /// lambda[i] = delta[i][Ys] / delta[-1][Ys]
    struct AffineParam {
        void clear() {
            Y.clear();
            lambda.clear();
            delta.clear();
        }
        // index for V
        std::vector<int> Y;
        std::unordered_map<int, double> lambda;
        std::unordered_map<int, std::unordered_map<std::unordered_set<int>, double, SetHash>> delta;
    };

public:
    static_assert(DIM > 0, "GJK algorithm works on dimension > 0");
    using SupportFunc = std::function<SupportVertex<DIM>(const Eigen::Vector<double, DIM> &)>;
    struct SupportVertexPairHash {
        size_t operator()(const std::pair<SupportVertex<DIM>, SupportVertex<DIM>> &p) const {
            size_t seed = 0;
            hashCombine<SupportVertex<DIM>>(seed, p.first);
            hashCombine<SupportVertex<DIM>>(seed, p.second);
            return seed;
        }
    };
    ConvexCollision(SupportFunc convex_a_sfunc, SupportFunc convex_b_sfunc)
        : convex_a_sfunc_(std::move(convex_a_sfunc)), convex_b_sfunc_(convex_b_sfunc) {
        generateSubsets();
    }
    /// \brief Get distance of two convex
    template <typename RetT = ConvexCollisionResult<DIM>> std::enable_if_t<DIM <= 3, RetT> distance() {
        std::unordered_map<int, Eigen::Vector<double, DIM>> V_hat;
        AffineParam affine_param;
        Eigen::Vector<double, DIM> vk = gjkInternal(affine_param, V_hat);
        double distance = vk.norm();
        if (distance < 1e-16 && affine_param.lambda.size() > 1) {
            // distance close to 0 and simplex is at least degree one, penetration may happen
            return epa(affine_param.lambda, V_hat);
        }
        // no collision
        return generateResult(false, distance, affine_param.lambda);
    }
    ConvexCollisionResult<DIM> generateResult(bool collide, double dist,
                                              const std::unordered_map<int, double> &lambda) {
        ConvexCollisionResult<DIM> result;
        result.collide = collide;
        result.distance = dist;
        std::cout << "distance=" << result.distance << std::endl;
        std::unordered_set<int> a_vids;
        std::unordered_set<int> b_vids;
        for (auto iter = lambda.begin(); iter != lambda.end(); ++iter) {
            const SupportVertex<DIM> &a = minkov_to_shape_[iter->first].first;
            const SupportVertex<DIM> &b = minkov_to_shape_[iter->first].second;
            if (a.vertex_id) {
                a_vids.insert(a.vertex_id.value());
            }
            if (b.vertex_id) {
                b_vids.insert(b.vertex_id.value());
            }
            result.info_a.witness_pos += iter->second * a.pos;
            result.info_b.witness_pos += iter->second * b.pos;
        }
        if (!a_vids.empty()) {
            result.info_a.vertex_ids = std::move(a_vids);
            std::cout << "shape a vids=" << setString(result.info_a.vertex_ids.value()) << std::endl;
        }
        if (!b_vids.empty()) {
            result.info_b.vertex_ids = std::move(b_vids);
            std::cout << "shape b vids=" << setString(result.info_b.vertex_ids.value()) << std::endl;
        }
        std::cout << "witness a=" << result.info_a.witness_pos << std::endl;
        std::cout << "witness b=" << result.info_b.witness_pos << std::endl;
        return result;
    }
    /// \brief GJK algorithm
    // https://graphics.stanford.edu/courses/cs448b-00-winter/papers/gilbert.pdf
    ConvexCollisionResult<DIM> gjk() {

        std::unordered_map<int, Eigen::Vector<double, DIM>> V_hat;
        AffineParam affine_param;
        Eigen::Vector<double, DIM> vk = gjkInternal(affine_param, V_hat);

        double distance = vk.norm();
        return generateResult(distance < 1e-16, distance, affine_param.lambda);
    }

private:
    Eigen::Vector<double, DIM> gjkInternal(AffineParam &affine_param,
                                           std::unordered_map<int, Eigen::Vector<double, DIM>> &V_hat) {
        int k = 0;
        auto witness = supportVertexPair(Eigen::Vector<double, DIM>::UnitX());
        vertex_index_[witness] = minkov_idx_;
        minkov_to_shape_[minkov_idx_++] = witness;
        std::unordered_map<int, Eigen::Vector<double, DIM>> V;
        V[0] = witness.first.pos - witness.second.pos;
        auto res = minDistanceToOrigin(V, affine_param);
        // one vertex must success
        Eigen::Vector<double, DIM> vk = res.value();
        std::cout << "first vk=" << vk << std::endl;

        constexpr int distance_subalgorithm = 0;
        constexpr int backup_procedure = 1;
        int algo = distance_subalgorithm;
        // |v_{k-1}|
        double prev_vk_norm = 0;
        double epi = 1e-8;
        while (std::abs(gk(vk)) > epi) {
            // set V_hat_k = Y_s
            for (const auto &lambda : affine_param.lambda) {
                V_hat[lambda.first] = V[lambda.first];
            }
            if ((k == 0 || vk.norm() < prev_vk_norm) && V_hat.size() <= DIM) {
                V = V_hat;
                // V_{k+1} = V_k U {s_k(-vk)}
                auto tmp = supportVertexPair(-vk);
                if (!vertex_index_.count(tmp)) {
                    vertex_index_[tmp] = minkov_idx_;
                    minkov_to_shape_[minkov_idx_] = tmp;
                    V[minkov_idx_++] = tmp.first.pos - tmp.second.pos;
                    std::cout << "V_" << minkov_idx_ - 1 << "=" << V[minkov_idx_ - 1] << std::endl;
                }

                prev_vk_norm = vk.norm();

                affine_param.clear();
                res = minDistanceToOrigin(V, affine_param);
                if (res) {
                    // Distance Subalgorithm
                    algo = distance_subalgorithm;
                    vk = res.value();
                    std::cout << "step 3 DS return vk=" << vk << std::endl;
                } else {
                    // Backup Procedure
                    algo = backup_procedure;
                    affine_param.lambda.clear();
                    vk = backupProcedure(V, affine_param);
                    std::cout << "step 3 BP return vk=" << vk << std::endl;
                }
                ++k;
            } else if (algo == backup_procedure) {
                // 5) Indicate error tolerance is not satisfied and stop
                std::cout << "step 5 BP return vk=" << vk << std::endl;
                break;
            } else {
                // 6) recalculate vk = v(Co Vk) using Backup Procedure
                affine_param.lambda.clear();
                vk = backupProcedure(V, affine_param);
                algo = backup_procedure;
                std::cout << "step 6 BP" << std::endl;
            }
        }
        for (const auto &lambda : affine_param.lambda) {
            V_hat[lambda.first] = V[lambda.first];
        }
        return vk;
    }
    /// \brief EPA algorithm
    /// https://graphics.stanford.edu/courses/cs468-01-fall/Papers/van-den-bergen.pdf
    template <typename RetT = ConvexCollisionResult<DIM>>
    std::enable_if_t<DIM <= 3, RetT> epa(const std::unordered_map<int, double> &lambda,
                                         const std::unordered_map<int, Eigen::Vector<double, DIM>> &V) {
        if constexpr (DIM == 1) {
            return epa1d(lambda, V);
        } else if constexpr (DIM == 2) {
            return epa2d(lambda, V);
        } else {
            return epa3d(lambda, V);
        }
    }
    struct ExpandResult {
        double min_dist{std::numeric_limits<double>::max()};
        std::unordered_map<int, double> lambda;
        Eigen::Vector<double, DIM> expand_dir;
        typename std::list<std::array<int, DIM>>::const_iterator simplex_iter;
    };
    ExpandResult expandSimplexes(const std::list<std::array<int, DIM>> &simplexes,
                                 const std::unordered_map<int, Eigen::Vector<double, DIM>> &simplex_vertex) {
        ExpandResult result;
        double min_dist = std::numeric_limits<double>::max();
        Eigen::Vector<double, DIM> lam;
        Eigen::Matrix<double, DIM, DIM> A{Eigen::Matrix<double, DIM, DIM>::Ones()};
        Eigen::Vector<double, DIM> b{Eigen::Vector<double, DIM>::UnitX()};
        Eigen::Vector<double, DIM> expand_dir;

        auto res_simplex = simplexes.begin();
        for (auto it = simplexes.begin(); it != simplexes.end(); ++it) {
            const std::array<int, DIM> &simp = *it;
            for (int i = 1; i < DIM; ++i) {
                for (int j = 0; j < DIM; ++j) {
                    A(i, j) = simplex_vertex.at(simp[j]).dot(simplex_vertex.at(simp[i]) - simplex_vertex.at(simp[0]));
                }
            }
            Eigen::Vector<double, DIM> l = A.inverse() * b;
            bool condition = true;
            Eigen::Vector<double, DIM> pos{Eigen::Vector<double, DIM>::Zero()};
            for (int i = 0; i < DIM; ++i) {
                // The point v is an internal point of the simplex iff for all i = 1,..,n ,
                // the value of lmabda_i is positive
                if (l(i) < 0) {
                    // skip lambda < 0 case
                    condition = false;
                    break;
                }
                pos += l(i) * simplex_vertex.at(simp[i]);
            }
            if (!condition) {
                continue;
            }
            std::cout << "lambda=" << l << std::endl;
            std::cout << "pos=" << pos.norm() << std::endl;
            if (pos.norm() < result.min_dist) {
                expand_dir = pos;
                min_dist = pos.norm();
                res_simplex = it;
                lam = l;
            }
        }
        result.expand_dir = std::move(expand_dir);
        result.min_dist = min_dist;
        const std::array<int, DIM> &simp = *res_simplex;
        for (int i = 0; i < DIM; ++i) {
            result.lambda[simp[i]] = lam(i);
        }
        result.simplex_iter = res_simplex;

        return result;
    }
    ConvexCollisionResult<DIM> nearestOnEdge(const std::unordered_map<int, double> &lambda,
                                             const std::unordered_map<int, Eigen::Vector<double, DIM>> &V) {
        ConvexCollisionResult<DIM> result;
        double dist = std::numeric_limits<double>::max();
        int vid = -1;
        for (auto it = lambda.begin(); it != lambda.end(); ++it) {
            if (V.at(it->first).norm() < dist) {
                dist = V.at(it->first).norm();
                vid = it->first;
            }
        }
        std::unordered_map<int, double> lam;
        lam[vid] = 1;
        return generateResult(true, -dist, lam);
    }
    std::list<std::array<int, DIM>>
    generateSimplexes(const std::unordered_map<int, double> &lambda,
                      std::unordered_map<int, Eigen::Vector<double, DIM>> &simplex_vertex) {
        int simplex_size = lambda.size();
        std::list<std::array<int, DIM>> simplexes;
        if (simplex_size == DIM) {
            // expand, 2d is edge, 3d is triangle
            int v_size = simplex_size;
            std::array<Eigen::Vector<double, DIM>, DIM> v_pos;
            std::array<int, DIM> v_idx;
            int i = 0;
            for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                v_pos[i] = simplex_vertex[it->first];
                v_idx[i++] = it->first;
            }
            Eigen::Vector<double, DIM> normal_dir;
            if constexpr (DIM == 2) {
                Eigen::Vector<double, DIM> edge = v_pos[1] - v_pos[0];
                normal_dir = Eigen::Vector<double, DIM>(-edge(1), edge(0));
            } else if constexpr (DIM == 3) {
                Eigen::Vector<double, DIM> e1 = v_pos[1] - v_pos[0];
                Eigen::Vector<double, DIM> e2 = v_pos[2] - v_pos[0];
                normal_dir = e1.cross(e2).normalized();
            }
            auto witness = supportVertexPair(normal_dir);
            int expand_idx = 0;
            if (!vertex_index_.count(witness)) {
                vertex_index_[witness] = minkov_idx_;
                minkov_to_shape_[minkov_idx_] = witness;
                expand_idx = minkov_idx_++;
            } else {
                expand_idx = vertex_index_[witness];
            }
            if (!simplex_vertex.count(expand_idx)) {
                // expand vertex is not on current edge
                if constexpr (DIM == 2) {
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[1]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[1], expand_idx});
                    simplexes.emplace_back(std::array<int, DIM>{expand_idx, v_idx[0]});
                } else if constexpr (DIM == 3) {
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[2], v_idx[1]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[1], expand_idx});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[2], v_idx[0], expand_idx});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[1], v_idx[2], expand_idx});
                }
                simplex_vertex[expand_idx] = witness.first.pos - witness.second.pos;
                ++v_size;
            }
            if (v_size == DIM) {
                // cannot expand on normal_dir, try expand on -normal_dir
                witness = supportVertexPair(-normal_dir);
                if (!vertex_index_.count(witness)) {
                    vertex_index_[witness] = minkov_idx_;
                    minkov_to_shape_[minkov_idx_] = witness;
                    expand_idx = minkov_idx_++;
                } else {
                    expand_idx = vertex_index_[witness];
                }
                if (!simplex_vertex.count(expand_idx)) {
                    // expand vertex is not in current triangle
                    if constexpr (DIM == 2) {
                        simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[1]});
                        simplexes.emplace_back(std::array<int, DIM>{v_idx[1], expand_idx});
                        simplexes.emplace_back(std::array<int, DIM>{expand_idx, v_idx[0]});
                    } else if constexpr (DIM == 3) {
                        simplexes.emplace_back(std::array<int, 3>{v_idx[0], v_idx[1], v_idx[2]});
                        simplexes.emplace_back(std::array<int, 3>{v_idx[1], v_idx[0], expand_idx});
                        simplexes.emplace_back(std::array<int, 3>{v_idx[0], v_idx[2], expand_idx});
                        simplexes.emplace_back(std::array<int, 3>{v_idx[2], v_idx[1], expand_idx});
                    }
                    simplex_vertex[expand_idx] = witness.first.pos - witness.second.pos;
                    ++v_size;
                }
            }
        } else if (simplex_size == DIM + 1) {
            // 2d triangle, 3d tetra
            std::cout << "on simplex" << std::endl;
            std::array<Eigen::Vector<double, DIM>, DIM + 1> v_pos;
            std::array<int, DIM + 1> v_idx;
            int i = 0;
            for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                v_pos[i] = simplex_vertex[it->first];
                v_idx[i++] = it->first;
            }
            double orient = orientND<double, DIM>(v_pos);
            if (orient > 0) {
                if constexpr (DIM == 2) {
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[1]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[1], v_idx[2]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[2], v_idx[0]});
                } else if constexpr (DIM == 3) {
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[1], v_idx[2]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[1], v_idx[0], v_idx[3]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[2], v_idx[1], v_idx[3]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[2], v_idx[3]});
                }
            } else {
                if constexpr (DIM == 2) {
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[2]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[2], v_idx[1]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[1], v_idx[0]});
                } else if constexpr (DIM == 3) {
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[2], v_idx[1]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[0], v_idx[1], v_idx[3]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[1], v_idx[2], v_idx[3]});
                    simplexes.emplace_back(std::array<int, DIM>{v_idx[2], v_idx[0], v_idx[3]});
                }
            }
        }
        return simplexes;
    }

    ConvexCollisionResult<DIM> epaMainloop(std::list<std::array<int, DIM>> &simplexes,
                                           std::unordered_map<int, Eigen::Vector<double, DIM>> &simplex_vertex) {
        ConvexCollisionResult<DIM> result;
        Eigen::Vector<double, DIM> prev_expand{Eigen::Vector<double, DIM>::Zero()};
        // int max_iter = 20;
        while (true) {
            // find nearest point on simplex
            ExpandResult expand_res = expandSimplexes(simplexes, simplex_vertex);
            if (std::abs(expand_res.expand_dir.normalized().dot(prev_expand.normalized()) - 1) < 1e-8) {
                // dir error is under tolerance
                std::cout << "under tolarence " << std::endl;
                result = generateResult(true, -expand_res.min_dist, expand_res.lambda);
                break;
            }
            prev_expand = expand_res.expand_dir;
            auto witness = supportVertexPair(expand_res.expand_dir);
            int expand_idx = 0;
            if (!vertex_index_.count(witness)) {
                vertex_index_[witness] = minkov_idx_;
                minkov_to_shape_[minkov_idx_] = witness;
                expand_idx = minkov_idx_++;
            } else {
                expand_idx = vertex_index_[witness];
            }
            if (!simplex_vertex.count(expand_idx)) {
                simplex_vertex[expand_idx] = witness.first.pos - witness.second.pos;
                // add new edge remove old edge
                std::array<int, DIM> simp = *expand_res.simplex_iter;
                simplexes.erase(expand_res.simplex_iter);
                if constexpr (DIM == 2) {
                    simplexes.emplace_back(std::array<int, DIM>{simp[0], expand_idx});
                    simplexes.emplace_back(std::array<int, DIM>{expand_idx, simp[1]});
                } else if constexpr (DIM == 3) {
                    simplexes.emplace_back(std::array<int, DIM>{simp[0], simp[1], expand_idx});
                    simplexes.emplace_back(std::array<int, DIM>{simp[1], simp[2], expand_idx});
                    simplexes.emplace_back(std::array<int, DIM>{simp[0], simp[2], expand_idx});
                }
            } else {
                // can not expand, already on boundry and get dist
                std::cout << "can not expand" << std::endl;
                result = generateResult(true, -expand_res.min_dist, expand_res.lambda);
                break;
            }
        }
        return result;
    }
    template <typename RetT = ConvexCollisionResult<DIM>>
    std::enable_if_t<DIM == 1, RetT> epa1d(const std::unordered_map<int, double> &lambda,
                                           const std::unordered_map<int, Eigen::Vector<double, DIM>> &V) {
        return nearestOnEdge(lambda, V);
    }
    template <typename RetT = ConvexCollisionResult<DIM>>
    std::enable_if_t<DIM == 2, RetT> epa2d(const std::unordered_map<int, double> &lambda,
                                           const std::unordered_map<int, Eigen::Vector<double, DIM>> &V) {
        ConvexCollisionResult<DIM> result;
        std::unordered_map<int, Eigen::Vector<double, DIM>> simplex_vertex = V;
        std::list<std::array<int, DIM>> simplexes = generateSimplexes(lambda, simplex_vertex);
        // can not expand any more, use mindist as penetration depth
        if (simplex_vertex.size() == DIM) {
            std::cout << "simplex can not expand" << std::endl;
            double dist = std::numeric_limits<double>::max();
            int vid = -1;
            for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                if (simplex_vertex[it->first].norm() < dist) {
                    dist = simplex_vertex[it->first].norm();
                    vid = it->first;
                }
            }
            std::unordered_map<int, double> lam;
            lam[vid] = 1;
            return generateResult(true, -dist, lam);
        }
        return epaMainloop(simplexes, simplex_vertex);
    }
    template <typename RetT = ConvexCollisionResult<DIM>>
    std::enable_if_t<DIM == 3, RetT> epa3d(const std::unordered_map<int, double> &lambda,
                                           const std::unordered_map<int, Eigen::Vector<double, DIM>> &V) {
        ConvexCollisionResult<DIM> result;
        if (lambda.size() == 2) {
            std::cout << "on segment" << std::endl;
            return nearestOnEdge(lambda, V);
        }
        std::unordered_map<int, Eigen::Vector<double, DIM>> simplex_vertex = V;
        std::list<std::array<int, DIM>> simplexes = generateSimplexes(lambda, simplex_vertex);
        // can not expand any more, use mindist as penetration depth
        if (simplex_vertex.size() == DIM) {
            std::cout << "simplex can not expand" << std::endl;
            double dist = std::numeric_limits<double>::max();
            int vid = -1;
            for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                if (simplex_vertex[it->first].norm() < dist) {
                    dist = simplex_vertex[it->first].norm();
                    vid = it->first;
                }
            }
            std::unordered_map<int, double> lam;
            lam[vid] = 1;
            return generateResult(true, -dist, lam);
        }
        return epaMainloop(simplexes, simplex_vertex);
    }
    std::string setString(const std::unordered_set<int> &s) const {
        std::string str = "{";
        int i = 0;
        for (const auto &val : s) {
            str += std::to_string(val);
            if (i < s.size() - 1) {
                str += ", ";
            }
            ++i;
        }
        str += "}";
        return str;
    }
    /// \brief g_k(x) = |x|^2 + h_k(-x)
    double gk(const Eigen::Vector<double, DIM> &x) const { return x.squaredNorm() + supportFunction(-x); }
    /// \brief h_k(v) = h_k1(v) + h_k2(-v), s_k(v) = s_k1(v) - s_k2(-v)
    /// h_k(v) = s_k(v).dot(v) is easy to verify
    double supportFunction(const Eigen::Vector<double, DIM> &v) const {
        SupportVertex<DIM> v_a = convex_a_sfunc_(v);
        SupportVertex<DIM> v_b = convex_b_sfunc_(-v);
        return v_a.result + v_b.result;
    }
    /// \brief support vertex
    std::pair<SupportVertex<DIM>, SupportVertex<DIM>> supportVertexPair(const Eigen::Vector<double, DIM> &v) {
        SupportVertex<DIM> v_a = convex_a_sfunc_(v);
        SupportVertex<DIM> v_b = convex_b_sfunc_(-v);
        return std::pair<SupportVertex<DIM>, SupportVertex<DIM>>{v_a, v_b};
    }
    /// \brief Generate all subsets for cache
    void generateSubsets() {
        std::vector<int> R_m(DIM + 1);
        for (int i = 0; i < DIM + 1; ++i) {
            R_m[i] = i;
            auto subsets = utils::subsets(R_m.begin(), R_m.begin() + i + 1, false);
            std::sort(subsets.begin(), subsets.end(), [](auto a, auto b) { return a.size() < b.size(); });
            all_subsets_[i] = std::move(subsets);
        }
    }

    /// \brief Distance subalgorithm
    Option<Eigen::Vector<double, DIM>> minDistanceToOrigin(const std::unordered_map<int, Eigen::Vector<double, DIM>> &V,
                                                           AffineParam &affine_param) {
        auto &Y = affine_param.Y;
        for (auto it = V.begin(); it != V.end(); ++it) {
            Y.emplace_back(it->first);
            std::cout << "index=" << Y.size() - 1 << ",val=" << it->second << std::endl;
        }

        const auto &sub_sets = all_subsets_[Y.size() - 1];
        auto &delta = affine_param.delta;
        for (int i = 0; i < Y.size(); ++i) {
            std::unordered_set<int> tmp;
            tmp.insert(i);
            delta[i][tmp] = 1;
        }
        for (int s = 0; s < sub_sets.size(); ++s) {
            const std::unordered_set<int> &Ys = sub_sets[s];
            std::cout << "set id=" << s << ", Ys:" << setString(Ys) << std::endl;
            std::unordered_set<int> complement = utils::setSubtract(sub_sets.back(), Ys);
            std::cout << "set compelement:" << setString(complement) << std::endl;
            // To be definitive, set k = min i, i \in Ys
            int k = V.size();
            for (const auto &i : Ys) {
                k = (i < k) ? i : k;
            }
            for (auto j_it = complement.begin(); j_it != complement.end(); ++j_it) {
                int j = *j_it;
                std::unordered_set<int> new_Ys(Ys);
                new_Ys.insert(j);
                delta[j][new_Ys] = 0;
                for (auto i_it = Ys.begin(); i_it != Ys.end(); ++i_it) {
                    int i = *i_it;
                    delta[j][new_Ys] += delta[i][Ys] * (V.at(Y[i]).dot(V.at(Y[k])) - V.at(Y[i]).dot(V.at(Y[j])));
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
                std::cout << "new Ys:" << setString(new_Ys) << std::endl;
                std::cout << "i=" << *it << ",delta_i_(new_Ys)=" << delta[*it][new_Ys] << std::endl;
                affine_independent &= (delta[*it][new_Ys] <= 1e-12);
            }
            if (affine_independent) {
                Eigen::Vector<double, DIM> tmp{Eigen::Vector<double, DIM>::Zero()};
                auto &lambda = affine_param.lambda;
                for (auto it = Ys.begin(); it != Ys.end(); ++it) {
                    lambda[Y[*it]] = delta[*it][Ys] / delta[-1][Ys];
                    tmp += lambda[Y[*it]] * V.at(Y[*it]);
                    std::cout << "lambda:" << *it << ", " << lambda[Y[*it]] << std::endl;
                }

                return tmp;
            }
        }
        return std::nullopt;
    }
    /// \brief Backup Procedure
    Eigen::Vector<double, DIM> backupProcedure(const std::unordered_map<int, Eigen::Vector<double, DIM>> &V,
                                               AffineParam &affine_param) {
        const std::vector<int> &Y = affine_param.Y;
        const auto &delta = affine_param.delta;
        std::cout << "BP" << std::endl;
        double min_dist = std::numeric_limits<double>::lowest();
        const auto &sub_sets = all_subsets_[V.size() - 1];
        std::unordered_set<int> result_Ys;
        for (int s = 0; s < sub_sets.size(); ++s) {
            const std::unordered_set<int> &Ys = sub_sets[s];
            bool condition = true;
            condition &= (delta.at(-1).at(Ys) > 0);
            // To be definitive, set k = min i, i \in Ys
            int k = V.size();
            for (const auto &i : Ys) {
                condition &= (delta.at(i).at(Ys) > 0);
                k = (i < k) ? i : k;
            }
            if (condition) {
                double v_square = 0;
                for (const auto &i : Ys) {
                    v_square += delta.at(i).at(Ys) * V.at(Y[i]).dot(V.at(Y[k]));
                }
                v_square /= delta.at(-1).at(Ys);
                if (v_square > min_dist) {
                    min_dist = v_square;
                    result_Ys = Ys;
                }
            }
        }
        Eigen::Vector<double, DIM> tmp{Eigen::Vector<double, DIM>::Zero()};
        auto &lambda = affine_param.lambda;
        for (auto iter = result_Ys.begin(); iter != result_Ys.end(); ++iter) {
            lambda[Y[*iter]] = delta.at(*iter).at(result_Ys) / delta.at(-1).at(result_Ys);
            tmp += lambda[Y[*iter]] * V.at(Y[*iter]);
            std::cout << "lambda:" << *iter << ", " << lambda[Y[*iter]] << std::endl;
        }
        return tmp;
    }

    SupportFunc convex_a_sfunc_;
    SupportFunc convex_b_sfunc_;
    int minkov_idx_{0};
    std::unordered_map<std::pair<SupportVertex<DIM>, SupportVertex<DIM>>, int> vertex_index_;
    std::unordered_map<int, std::pair<SupportVertex<DIM>, SupportVertex<DIM>>> minkov_to_shape_;
    std::array<std::vector<std::unordered_set<int>>, DIM + 1> all_subsets_;
};

using SupportVertex2d = SupportVertex<2>;
using SupportVertex3d = SupportVertex<3>;

using ConvexCollision2d = ConvexCollision<2>;
using ConvexCollision3d = ConvexCollision<3>;

} // namespace vernon::geometry

#endif