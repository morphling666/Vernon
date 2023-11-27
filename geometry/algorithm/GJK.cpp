#include "GJK.h"

namespace Vernon {
namespace Geometry {

Eigen::Vector3f GJK::minDistanceOfOrigin(std::unordered_map<int, Eigen::Vector3f> &V,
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
            affine_independent &= (delta[*it][new_Ys] <= 1e-6);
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

GJKResult GJK::convexDistance() {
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
    float gk_val = std::abs(gk(vk));
    while (std::abs(gk_val) > 1e-4) {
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
        float tmp_gk = std::abs(gk(vk));
        if (std::abs(tmp_gk - gk_val) < 1e-4) {
            break;
        }
        gk_val = tmp_gk;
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
        if (simplex_size < 5) {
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
                    } else {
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
                }
            }
        } else if (simplex_size == 4) {
            // triangle
            std::cout << "on tetrahedron" << std::endl;
            int v_size = 4;
            Eigen::MatrixXf vert(3, v_size);
            std::vector<int> global_id_vector;
            int idx = 0;
            for (auto it = lambda.begin(); it != lambda.end(); ++it) {
                vert.block(0, idx++, 3, 1) = V[it->first];
                global_id_vector.emplace_back(it->first);
            }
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
                } else {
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
            }
        }
    }
    return result;
}

} // namespace Geometry
} // namespace Vernon