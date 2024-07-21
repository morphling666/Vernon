#include "GJK.h"
#include "base.h"
#include "geometry/mesh/mesh.h"
namespace Vernon {
namespace Geometry {

Eigen::Vector3d GJK::minDistanceOfOrigin(std::unordered_map<int, Eigen::Vector3d> &V,
                                         std::unordered_map<int, double> &lambda) {
    std::vector<int> Y;
    for (auto it = V.begin(); it != V.end(); ++it) {
        Y.emplace_back(it->first);
    }
    std::unordered_map<int, std::unordered_map<std::unordered_set<int>, double, SetHash>> delta;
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
            affine_independent &= (delta[*it][Ys] > -1e-9);
            std::cout << "i=" << *it << ",delta_i_(Ys)=" << delta[*it][Ys] << std::endl;
            // std::cout<<"affine_independent="<<affine_independent<<std::endl;
            delta[-1][Ys] += delta[*it][Ys];
        }
        affine_independent &= (delta[-1][Ys] > 0);
        std::cout << "delta(Ys)=" << delta[-1][Ys] << std::endl;
        for (auto it = complement.begin(); it != complement.end(); ++it) {
            std::unordered_set<int> new_Ys(Ys);
            new_Ys.insert(*it);
            std::cout << "i=" << *it << ",delta_i_(new_Ys)=" << delta[*it][new_Ys] << std::endl;
            affine_independent &= (delta[*it][new_Ys] <= 1e-10);
        }
        if (affine_independent) {
            Eigen::Vector3d tmp(0, 0, 0);
            for (auto it = Ys.begin(); it != Ys.end(); ++it) {
                lambda[Y[*it]] = delta[*it][Ys] / delta[-1][Ys];
                tmp += lambda[Y[*it]] * V[Y[*it]];
                std::cout << "lambda:" << *it << ", " << lambda[Y[*it]] << std::endl;
            }
            return tmp;
        }
    }
    throw std::runtime_error("not find convex");
    return Eigen::Vector3d::Zero();
}

CollsionResult GJK::convexDistance() {
    CollsionResult result;
    std::pair<int, int> witness = supportVertexIndex(Eigen::Vector3d(1, 0, 0));
    vertex_index[witness] = minkov_idx++;
    minkov_to_shape[minkov_idx - 1] = witness;
    std::unordered_map<int, Eigen::Vector3d> V;
    V[0] = shape_a.points[witness.first] - shape_b.points[witness.second];
    int k = 0;
    if (V[0].norm() < 1e-6)
        result.collide = true;
    std::unordered_map<int, double> lambda;
    Eigen::Vector3d vk = minDistanceOfOrigin(V, lambda);
    double gk_val = std::abs(gk(vk));
    while (std::abs(gk_val) > 1e-8) {
        // std::cout << "vk=" << vk << ",gk=" << std::abs(gk(vk)) << std::endl;
        std::pair<int, int> tmp = supportVertexIndex(-vk);
        if (!vertex_index.count(tmp)) {
            vertex_index[tmp] = minkov_idx++;
            minkov_to_shape[minkov_idx - 1] = tmp;
        }
        int cur_idx = vertex_index[tmp];
        std::unordered_map<int, Eigen::Vector3d> V_hat;
        for (auto it = lambda.begin(); it != lambda.end(); ++it) {
            V_hat[it->first] = V[it->first];
        }
        V = V_hat;
        if (!V.count(cur_idx)) {
            Eigen::Vector3d new_point = shape_a.points[tmp.first] - shape_b.points[tmp.second];
            V.insert(std::pair<int, Eigen::Vector3d>{cur_idx, new_point});
        }
        if (containOrigin(V)) {
            result.collide = true;
        }
        lambda.clear();
        vk = minDistanceOfOrigin(V, lambda);
        double tmp_val = std::abs(gk(vk));
        if (std::abs(tmp_val - gk_val) < 1e-10) {
            // std::cout<<"tmp_val="<<tmp_val<<std::endl;
            break;
        }
        gk_val = tmp_val;
    }
    std::cout << "gk_val=" << gk_val << std::endl;
    result.distance = vk.norm();
    for (auto it = lambda.begin(); it != lambda.end(); ++it) {
        int a = minkov_to_shape[it->first].first;
        int b = minkov_to_shape[it->first].second;
        result.witness_a += it->second * shape_a.points[a];
        result.witness_b += it->second * shape_b.points[b];
    }
    if (result.collide && lambda.size() > 1) {
        // calculate penetration depth
        result = minPenetrationDepth(lambda, V);
    }
    return result;
}

CollsionResult GJK::minPenetrationDepth(const std::unordered_map<int, double> &lambda,
                                        std::unordered_map<int, Eigen::Vector3d> &V) {
    CollsionResult result;
    result.collide = true;
    std::list<std::array<int, 3>> simplexes;
    std::unordered_map<int, Eigen::Vector3d> simplex_vertex;
    for (auto it = lambda.begin(); it != lambda.end(); ++it) {
        simplex_vertex[it->first] = V[it->first];
    }
    int simplex_size = lambda.size();
    if (simplex_size == 2) {
        // segment
        std::cout << "on segment" << std::endl;
        double dist = std::numeric_limits<double>::max();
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
        return result;
    } else if (simplex_size == 3) {
        // triangle
        std::cout << "on triangle" << std::endl;
        int v_size = 3;
        Eigen::Vector3d vert[3];
        int vert_idx[3];
        int i = 0;
        for (auto it = lambda.begin(); it != lambda.end(); ++it, ++i) {
            vert[i] = V[it->first];
            vert_idx[i] = it->first;
        }
        Eigen::Vector3d e1 = vert[1] - vert[0];
        Eigen::Vector3d e2 = vert[2] - vert[0];
        Eigen::Vector3d dir = e1.cross(e2).normalized();
        // try to expand to a tetrahedron
        std::pair<int, int> witness = supportVertexIndex(dir);
        int expand_idx = 0;
        if (!vertex_index.count(witness)) {
            vertex_index[witness] = minkov_idx++;
            minkov_to_shape[minkov_idx - 1] = witness;
            expand_idx = minkov_idx - 1;
        } else {
            expand_idx = vertex_index[witness];
        }
        if (!simplex_vertex.count(expand_idx)) {
            // expand vertex is not in current triangle
            simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[2], vert_idx[1]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[1], expand_idx});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[2], vert_idx[0], expand_idx});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[1], vert_idx[2], expand_idx});
            simplex_vertex[expand_idx] = shape_a.points[witness.first] - shape_b.points[witness.second];
            ++v_size;
        }
        if (v_size == 3) {
            witness = supportVertexIndex(-dir);
            if (!vertex_index.count(witness)) {
                vertex_index[witness] = minkov_idx++;
                minkov_to_shape[minkov_idx - 1] = witness;
                expand_idx = minkov_idx - 1;
            } else {
                expand_idx = vertex_index[witness];
            }
            if (!simplex_vertex.count(expand_idx)) {
                // expand vertex is not in current triangle
                simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[1], vert_idx[2]});
                simplexes.emplace_back(std::array<int, 3>{vert_idx[1], vert_idx[0], expand_idx});
                simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[2], expand_idx});
                simplexes.emplace_back(std::array<int, 3>{vert_idx[2], vert_idx[1], expand_idx});
                simplex_vertex[expand_idx] = shape_a.points[witness.first] - shape_b.points[witness.second];
                ++v_size;
            }
        }
        // can not expand any more, use mindist as penetration depth
        if (v_size == 3) {
            std::cout << "triangle can not expand" << std::endl;
            double dist = std::numeric_limits<double>::max();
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
        }
    } else if (simplex_size == 4) {
        // tetra
        std::cout << "on tetrahedron" << std::endl;
        int v_size = 4;
        Eigen::Vector3d vert[4];
        int vert_idx[4];
        int i = 0;
        for (auto it = lambda.begin(); it != lambda.end(); ++it, ++i) {
            vert[i] = V[it->first];
            vert_idx[i] = it->first;
        }
        double orient = orientND(std::array<Eigen::Vector3d, 4>{vert[0], vert[1], vert[2], vert[3]});
        if (orient > 0) {
            simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[1], vert_idx[2]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[1], vert_idx[0], vert_idx[3]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[2], vert_idx[1], vert_idx[3]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[2], vert_idx[3]});
        } else {
            simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[2], vert_idx[1]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[0], vert_idx[1], vert_idx[3]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[1], vert_idx[2], vert_idx[3]});
            simplexes.emplace_back(std::array<int, 3>{vert_idx[2], vert_idx[0], vert_idx[3]});
        }
    }
    // start loop
    Eigen::Vector3d prev_expand(0, 0, 0);
    while (1) {
        double min_dist = std::numeric_limits<double>::max();
        Eigen::Vector3d lam;
        Eigen::Matrix3d A;
        Eigen::Vector3d b;
        Eigen::Vector3d expand_dir;
        b << 1, 0, 0;
        A.setOnes();
        auto res_simplex = simplexes.begin();
        for (auto it = simplexes.begin(); it != simplexes.end(); ++it) {
            std::array<int, 3> &tri = *it;
            for (int i = 1; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    A(i, j) = simplex_vertex[tri[j]].dot(simplex_vertex[tri[i]] - simplex_vertex[tri[0]]);
                }
            }
            Eigen::Vector3d l = A.inverse() * b;
            if (l(0) < 0 || l(1) < 0 || l(2) < 0)
                continue;
            Eigen::Vector3d pos =
                l(0) * simplex_vertex[tri[0]] + l(1) * simplex_vertex[tri[1]] + l(2) * simplex_vertex[tri[2]];
            std::cout << "lambda=" << l << std::endl;
            std::cout << "pos=" << pos.norm() << std::endl;
            if (pos.norm() < min_dist) {
                expand_dir = pos;
                min_dist = pos.norm();
                res_simplex = it;
                lam = l;
            }
        }
        if (std::abs(expand_dir.norm() - prev_expand.norm()) < 1e-8 &&
            std::abs(expand_dir.normalized().dot(prev_expand.normalized()) - 1) < 1e-8) {
            // dir error is under tolerance
            std::cout << "under tolarence, lambda" << lam << std::endl;
            std::array<int, 3> &tri = *res_simplex;
            Eigen::Vector3d pos =
                lam(0) * simplex_vertex[tri[0]] + lam(1) * simplex_vertex[tri[1]] + lam(2) * simplex_vertex[tri[2]];
            int a1 = minkov_to_shape[tri[0]].first;
            int b1 = minkov_to_shape[tri[0]].second;
            int a2 = minkov_to_shape[tri[1]].first;
            int b2 = minkov_to_shape[tri[1]].second;
            int a3 = minkov_to_shape[tri[2]].first;
            int b3 = minkov_to_shape[tri[2]].second;
            result.distance = -min_dist;
            result.witness_a = lam(0) * shape_a.points[a1] + lam(1) * shape_a.points[a2] + lam(2) * shape_a.points[a3];
            result.witness_b = lam(0) * shape_b.points[b1] + lam(1) * shape_b.points[b2] + lam(2) * shape_b.points[b3];
            break;
        }
        prev_expand = expand_dir;
        std::pair<int, int> witness = supportVertexIndex(expand_dir);
        int expand_idx = 0;
        if (!vertex_index.count(witness)) {
            vertex_index[witness] = minkov_idx++;
            minkov_to_shape[minkov_idx - 1] = witness;
            expand_idx = minkov_idx - 1;
        } else {
            expand_idx = vertex_index[witness];
        }
        if (!simplex_vertex.count(expand_idx)) {
            simplex_vertex[expand_idx] = shape_a.points[witness.first] - shape_b.points[witness.second];
            // simplex add face
            std::unordered_set<UndirectedEdge, UndirectedEdge::Hash> edges;
            for (auto it = simplexes.begin(); it != simplexes.end();) {
                auto s = *it;
                // visible to expand vertex
                Eigen::Vector3d normal = (simplex_vertex[s[1]] - simplex_vertex[s[0]])
                                             .cross(simplex_vertex[s[2]] - simplex_vertex[s[0]])
                                             .normalized();
                if (normal.dot(simplex_vertex[expand_idx] - simplex_vertex[s[0]]) > 1e-10) {
                    UndirectedEdge e1(s[0], s[1]);
                    if (edges.count(e1))
                        edges.erase(e1);
                    else
                        edges.insert(e1);
                    UndirectedEdge e2(s[1], s[2]);
                    if (edges.count(e2))
                        edges.erase(e2);
                    else
                        edges.insert(e2);
                    UndirectedEdge e3(s[2], s[0]);
                    if (edges.count(e3))
                        edges.erase(e3);
                    else
                        edges.insert(e3);
                    it = simplexes.erase(it);
                } else {
                    ++it;
                }
            }
            for (auto &edge : edges) {
                simplexes.emplace_back(std::array<int, 3>{edge.u, edge.v, expand_idx});
            }
        } else {
            // can not expand, already on boundry and get dist
            std::cout << "can not expand, lambda=" << lam << std::endl;
            std::array<int, 3> &tri = *res_simplex;
            Eigen::Vector3d pos =
                lam(0) * simplex_vertex[tri[0]] + lam(1) * simplex_vertex[tri[1]] + lam(2) * simplex_vertex[tri[2]];
            int a1 = minkov_to_shape[tri[0]].first;
            int b1 = minkov_to_shape[tri[0]].second;
            int a2 = minkov_to_shape[tri[1]].first;
            int b2 = minkov_to_shape[tri[1]].second;
            int a3 = minkov_to_shape[tri[2]].first;
            int b3 = minkov_to_shape[tri[2]].second;
            result.distance = -min_dist;
            result.witness_a = lam(0) * shape_a.points[a1] + lam(1) * shape_a.points[a2] + lam(2) * shape_a.points[a3];
            result.witness_b = lam(0) * shape_b.points[b1] + lam(1) * shape_b.points[b2] + lam(2) * shape_b.points[b3];
            break;
        }
    }
    return result;
}

} // namespace Geometry
} // namespace Vernon