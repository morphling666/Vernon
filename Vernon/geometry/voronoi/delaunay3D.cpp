#include "delaunay3D.h"
#include "render/camera.h"

namespace vernon {
namespace geometry {
namespace Delaunay {

float Delaunay3D::inSphere(int t_id, const Eigen::Vector3f &u) {
    if (ghost_tetra.find(t_id) == ghost_tetra.end()) {
        // in 3d shpere
        float sphere_sign = inHyperSphereND<float, 3>(
            std::array<Eigen::Vector3f, 4>{tetra[t_id]->vertex[0]->pos, tetra[t_id]->vertex[1]->pos,
                                           tetra[t_id]->vertex[2]->pos, tetra[t_id]->vertex[3]->pos},
            u);
        if (orientND<float, 3>(std::array<Eigen::Vector3f, 4>{tetra[t_id]->vertex[0]->pos, tetra[t_id]->vertex[1]->pos,
                                                              tetra[t_id]->vertex[2]->pos,
                                                              tetra[t_id]->vertex[3]->pos}) > 0)
            return sphere_sign;
        else
            return -sphere_sign;
    } else {
        // in hyperplane or on facet circle
        // std::cout << "ghost sphere dist=" << orient_facet[ghost_tetra[t_id].second]->distance(u) << std::endl;
        return orient_facet[ghost_tetra[t_id].second]->distance(u);
    }
}

bool Delaunay3D::inTetrahedron(int t_id, const Eigen::Vector3f &u) {
    for (int i = 0; i < 4; ++i) {
        std::array<Eigen::Vector3f, 4> sub_te{u, tetra[t_id]->facet[i]->vertex[0]->pos,
                                              tetra[t_id]->facet[i]->vertex[1]->pos,
                                              tetra[t_id]->facet[i]->vertex[2]->pos};
        if (orientND(sub_te) < 0) {
            // std::cout<<"here"<<std::endl;
            return false;
        }
    }
    return true;
}

void Delaunay3D::recursiveFind(std::unordered_set<int> &bad_tetra, int t_id, Eigen::Vector3f &u) {
    for (int i = 0; i < 4; ++i) {
        Tetrahedral *adj = tetra[t_id]->facet[i]->pair->tedtra;
        if (adj && bad_tetra.find(adj->tetra_id) == bad_tetra.end() && inSphere(adj->tetra_id, u) > 0) {
            bad_tetra.insert(adj->tetra_id);
            recursiveFind(bad_tetra, adj->tetra_id, u);
        }
    }
}

void Delaunay3D::insertVertex(int v_id) {
    std::unordered_set<int> bad_tetra;
    /*for (auto it = ghost_tetra.begin(); it != ghost_tetra.end(); ++it) {
        if (inSphere(it->first, vertex_map[v_id]->pos) > 0) {
            bad_tetra.insert(it->first);
            recursiveFind(bad_tetra, it->first, vertex_map[v_id]->pos);
            break;
        }
    }
    if (!bad_tetra.size()) {
        for (auto it = tetra.begin(); it != tetra.end(); ++it) {
            if (ghost_tetra.find(it->first) == ghost_tetra.end() && inSphere(it->first, vertex_map[v_id]->pos) > 0) {
                bad_tetra.insert(it->first);
                recursiveFind(bad_tetra, it->first, vertex_map[v_id]->pos);
                break;
            }
        }
    }*/
    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
        if (inSphere(it->first, vertex_map[v_id]->pos) > 0) {
            bad_tetra.insert(it->first);
            recursiveFind(bad_tetra, it->first, vertex_map[v_id]->pos);
            break;
        }
    }
    //    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
    //        if (inTetrahedron(it->first, vertex_map[v_id]->pos)) {
    //            bad_tetra.insert(it->first);
    //            recursiveFind(bad_tetra, it->first, vertex_map[v_id]->pos);
    //            break;
    //        }
    //    }
    //    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
    //        if (inSphere(it->first, vertex_map[v_id]->pos) > 0) {
    //            bad_tetra.insert(it->first);
    //        }
    //    }
    std::unordered_map<std::string, std::pair<bool, int>> facet_id;
    std::unordered_map<std::string, std::array<int, 4>> facet_info;
    for (auto it = bad_tetra.begin(); it != bad_tetra.end(); ++it) {
        for (int i = 0; i < 4; ++i) {
            Tetrahedral *opposite_tetra = tetra[*it]->facet[i]->pair->tedtra;
            std::string sig = tetra[*it]->facet[i]->signature;
            if (opposite_tetra) {
                int t_id = tetra[*it]->facet[i]->pair->tedtra->tetra_id;
                if (bad_tetra.find(t_id) == bad_tetra.end()) {
                    facet_info[sig] =
                        std::array<int, 4>{orient_facet[sig]->vertex[0]->idx, orient_facet[sig]->vertex[1]->idx,
                                           orient_facet[sig]->vertex[2]->idx, v_id};
                    if (ghost_tetra.find(*it) != ghost_tetra.end())
                        facet_id[sig] = {true, ghost_tetra[*it].first};
                    else
                        facet_id[sig] = {false, -1};
                }
            } else {
                facet_info[sig] =
                    std::array<int, 4>{orient_facet[sig]->vertex[0]->idx, orient_facet[sig]->vertex[1]->idx,
                                       orient_facet[sig]->vertex[2]->idx, v_id};
                if (ghost_tetra.find(*it) != ghost_tetra.end())
                    facet_id[sig] = {true, ghost_tetra[*it].first};
                else
                    facet_id[sig] = {false, -1};
            }
        }
    }
    for (auto it = bad_tetra.begin(); it != bad_tetra.end(); ++it) {
        deleteTetrahedron(*it);
        if (ghost_tetra.find(*it) != ghost_tetra.end())
            ghost_tetra.erase(*it);
    }
    // std::cout<<"add star tetra"<<std::endl;
    for (auto it = facet_id.begin(); it != facet_id.end(); ++it) {
        // std::cout<<"add tetra, g_id="<<g_id<<std::endl;
        int t_id = addTetrahedron(facet_info[it->first]);
        if (it->second.first) {
            // std::cout << "ghost vertex id=" << it->second.second << std::endl;
            for (int i = 0; i < 4; ++i) {
                if (tetra[t_id]->vertex[i]->idx == it->second.second) {
                    ghost_tetra[t_id] = {it->second.second, tetra[t_id]->facet[i]->signature};
                    break;
                }
            }
        }
    }
    updateBoundry();
}

void Delaunay3D::addGhostTetrahedron(int idx) {
    for (auto it = boundry.begin(); it != boundry.end(); ++it) {
        std::array<int, 4> v_ids;
        v_ids[0] = it->second->vertex[0]->idx;
        v_ids[1] = it->second->vertex[1]->idx;
        v_ids[2] = it->second->vertex[2]->idx;
        v_ids[3] = idx;
        int t_id = addTetrahedron(v_ids);
        std::cout << "add ghost tetra, tid=" << t_id << std::endl;
        ghost_tetra[t_id] = {idx, it->first};
    }
    updateBoundry();
}
bool Delaunay3D::outsideTriangulation(int v_id) {
    bool outside = false;
    for (auto it = boundry.begin(); it != boundry.end(); ++it) {
        if (orientND<float, 3>(std::array<Eigen::Vector3f, 4>{vertex_map[v_id]->pos, it->second->vertex[0]->pos,
                                                              it->second->vertex[1]->pos, it->second->vertex[2]->pos}) >
            0) {
            outside = true;
            break;
        }
    }
    return outside;
}

void Delaunay3D::giantTetrahedronImpl() {
    geometry::AxisAlignedBound3f box(points.begin(), points.end());
    // normal.x() * (x-box.maxVertex.x()) + normal.y() * (y-box.maxVertex.y()) + normal.z() * (z-box.maxVertex.z())=0;
    Eigen::Vector3f giant_tetra_vertex[4];
    giant_tetra_vertex[0] = box.minVertex();
    float z = box.length(0) + box.length(1) + box.maxVertex().z();
    giant_tetra_vertex[1] = Eigen::Vector3f(box.minVertex().x(), box.minVertex().y(), z);
    float x = box.length(1) + box.length(2) + box.maxVertex().x();
    giant_tetra_vertex[2] = Eigen::Vector3f(x, box.minVertex().y(), box.minVertex().z());
    float y = box.length(0) + box.length(2) + box.maxVertex().y();
    giant_tetra_vertex[3] = Eigen::Vector3f(box.minVertex().x(), y, box.minVertex().z());

    Eigen::Vector3f center =
        (giant_tetra_vertex[0] + giant_tetra_vertex[1] + giant_tetra_vertex[2] + giant_tetra_vertex[3]) / 4;
    float scale_factor = 10;
    giant_tetra_vertex[0] = scale_factor * (giant_tetra_vertex[0] - center) + center;
    giant_tetra_vertex[1] = scale_factor * (giant_tetra_vertex[1] - center) + center;
    giant_tetra_vertex[2] = scale_factor * (giant_tetra_vertex[2] - center) + center;
    giant_tetra_vertex[3] = scale_factor * (giant_tetra_vertex[3] - center) + center;
    std::cout << "1=" << giant_tetra_vertex[0] << std::endl;
    std::cout << "2=" << giant_tetra_vertex[1] << std::endl;
    std::cout << "3=" << giant_tetra_vertex[2] << std::endl;
    std::cout << "4=" << giant_tetra_vertex[3] << std::endl;
    addVertex(0, giant_tetra_vertex[0]);
    addVertex(1, giant_tetra_vertex[1]);
    addVertex(2, giant_tetra_vertex[2]);
    addVertex(3, giant_tetra_vertex[3]);
    std::array<int, 4> vert{0, 1, 2, 3};

    addTetrahedron(vert);
    updateBoundry();

    for (int i = 0; i < points.size(); ++i) {
        int index = i + 4;
        addVertex(index, points[i]);
        if (!ghost_tetra.size() && outsideTriangulation(i)) {
            std::cout << "outside: " << index << std::endl;
            addGhostTetrahedron(index);
        } else {
            std::cout << "insert: " << index << std::endl;
            insertVertex(index);
        }
    }
    /*std::unordered_set<int> shell_tetra;
    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
        for (int i = 0; i < 4; ++i) {
            int v_id = it->second->vertex[i]->idx;
            if (v_id == 0 || v_id == 1 || v_id == 2 || v_id == 3) {
                shell_tetra.insert(it->first);
                break;
            }
        }
    }
    for (auto it = shell_tetra.begin(); it != shell_tetra.end(); ++it) {
        deleteTetrahedron(*it);
    }*/
}

void Delaunay3D::ghostTetrahedronImpl() {
    std::array<Eigen::Vector3f, 4> first_tetra{points[0], points[1], points[2], points[3]};
    addVertex(0, points[0]);
    addVertex(1, points[1]);
    addVertex(2, points[2]);
    addVertex(3, points[3]);
    if (orientND(first_tetra) < 0) {
        std::array<int, 4> vert{0, 1, 2, 3};
        addTetrahedron(vert);
    } else {
        std::array<int, 4> vert{0, 3, 2, 1};
        addTetrahedron(vert);
    }
    int size = points.size();
    updateBoundry();
    for (int i = 4; i < size; ++i) {
        addVertex(i, points[i]);
        if (!ghost_tetra.size() && outsideTriangulation(i)) {
            std::cout << "outside: " << i << std::endl;
            addGhostTetrahedron(i);
        } else {
            std::cout << "insert: " << i << std::endl;
            insertVertex(i);
        }
    }
    //    std::unordered_set<int> shell_tetra;
    //    for (auto it = tetra.begin(); it != tetra.end();) {
    //        bool exist = false;
    //        for (int i = 0; i < 4; ++i) {
    //            std::array<Eigen::Vector3f, 4> te{it->second->vertex[i]->pos, it->second->facet[i]->vertex[0]->pos,
    //                                              it->second->facet[i]->vertex[1]->pos,
    //                                              it->second->facet[i]->vertex[2]->pos};
    //            if (orientND(te) < 0) {
    //                // shell_tetra.insert(it->first);
    //                exist = true;
    //                deleteTetrahedron((it++)->first);
    //                break;
    //            }
    //        }
    //        if (!exist)
    //            ++it;
    //    }
}

void Delaunay3D::tetrahedralize() {
    if (points.size() < 4)
        return;
    giantTetrahedronImpl();
    // ghostTetrahedronImpl();
}

void Delaunay3D::prepareRenderBuffer() {
    int index = 0;
    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
        Eigen::Vector3f centroid(0, 0, 0);
        for (int i = 0; i < 4; ++i) {
            centroid += it->second->vertex[i]->pos;
        }
        centroid /= 4;
        for (int i = 0; i < 4; ++i) {
            face_element_buffer.emplace_back(index);
            face_element_buffer.emplace_back(index + 1);
            face_element_buffer.emplace_back(index + 2);
            edge_element_buffer.emplace_back(index);
            edge_element_buffer.emplace_back(index + 1);
            edge_element_buffer.emplace_back(index);
            edge_element_buffer.emplace_back(index + 2);
            edge_element_buffer.emplace_back(index + 1);
            edge_element_buffer.emplace_back(index + 2);
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[2]->pos.x());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[2]->pos.y());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[2]->pos.z());
            vertex_buffer.emplace_back(centroid.x());
            vertex_buffer.emplace_back(centroid.y());
            vertex_buffer.emplace_back(centroid.z());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.x());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.y());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.z());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[1]->pos.x());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[1]->pos.y());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[1]->pos.z());
            vertex_buffer.emplace_back(centroid.x());
            vertex_buffer.emplace_back(centroid.y());
            vertex_buffer.emplace_back(centroid.z());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.x());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.y());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.z());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[0]->pos.x());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[0]->pos.y());
            vertex_buffer.emplace_back(it->second->facet[i]->vertex[0]->pos.z());
            vertex_buffer.emplace_back(centroid.x());
            vertex_buffer.emplace_back(centroid.y());
            vertex_buffer.emplace_back(centroid.z());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.x());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.y());
            vertex_buffer.emplace_back(-it->second->facet[i]->normal.z());
            index += 3;
        }
    }
}

void Delaunay3D::setConstrain(std::vector<std::vector<int>> &facet) {}

void Delaunay3D::segmentRecovery() {
    for (auto it = unique_facet.begin(); it != unique_facet.end(); ++it) {
        int u = it->second->pos_facet->vertex[0]->idx;
        int v = it->second->pos_facet->vertex[1]->idx;
        int w = it->second->pos_facet->vertex[2]->idx;
        float cos_vuw = (vertex_map[v]->pos - vertex_map[u]->pos).dot(vertex_map[w]->pos - vertex_map[u]->pos);
        float cos_uvw = (vertex_map[u]->pos - vertex_map[v]->pos).dot(vertex_map[w]->pos - vertex_map[v]->pos);
        float cos_uwv = (vertex_map[v]->pos - vertex_map[w]->pos).dot(vertex_map[u]->pos - vertex_map[w]->pos);
        if (cos_vuw > 0)
            vertex_acute[u] = true;
        if (cos_uvw > 0)
            vertex_acute[v] = true;
        if (cos_uwv > 0)
            vertex_acute[w] = true;
    }
    std::unordered_map<std::string, Segment *> new_constrain;
    std::unordered_set<std::string> split_edge;
    for (auto &edge : constrain_edge) {
        int u = edge.second->vertex[0]->idx;
        int v = edge.second->vertex[1]->idx;
        if (!vertex_acute[u] && !vertex_acute[v]) {
            std::cout << "type 1" << std::endl;
            sgement_type[edge.first] = 1;
        } else if (vertex_acute[u] && vertex_acute[v]) {
            std::cout << "type 3" << std::endl;
            Eigen::Vector3f mid = (edge.second->vertex[0]->pos + edge.second->vertex[1]->pos) / 2.0;
            //             std::cout<<"pos1="<<edge.second->vertex[0]->pos<<std::endl;
            //             std::cout<<"pos2="<<edge.second->vertex[1]->pos<<std::endl;
            //             std::cout<<"mid="<<mid<<std::endl;
            int index = points.size() + 4;
            std::string iv = Segment::segmentSignature(u, index);
            std::string vj = Segment::segmentSignature(v, index);
            points.emplace_back(mid);
            addVertex(index, mid);
            insertVertex(index);
            sgement_type[iv] = 2;
            sgement_type[vj] = 2;
            original_acute_vertex[u] = u;
            original_acute_vertex[v] = v;
            new_constrain[iv] = new Segment(vertex_map[u], vertex_map[index]);
            new_constrain[vj] = new Segment(vertex_map[v], vertex_map[index]);
            split_edge.insert(Segment::segmentSignature(u, v));
        } else {
            std::cout << "type 2" << std::endl;
            sgement_type[edge.first] = 2;
            if (vertex_acute[v]) {
                edge.second->vertex[0] = vertex_map[v];
                edge.second->vertex[1] = vertex_map[u];
                original_acute_vertex[v] = v;
            } else {
                original_acute_vertex[u] = u;
            }
        }
    }
    for (auto &c : new_constrain) {
        constrain_edge[c.first] = c.second;
        constrains.segment_sig[c.first] = false;
    }
    for (auto &e : split_edge) {
        delete constrain_edge[e];
        constrain_edge.erase(e);
        constrains.segment_sig.erase(e);
    }
    for (auto it = unique_facet.begin(); it != unique_facet.end(); ++it) {
        int u = it->second->pos_facet->vertex[0]->idx;
        int v = it->second->pos_facet->vertex[1]->idx;
        int w = it->second->pos_facet->vertex[2]->idx;
        std::string uv_sig = Segment::segmentSignature(u, v);
        std::string uw_sig = Segment::segmentSignature(u, w);
        std::string vw_sig = Segment::segmentSignature(v, w);
        if (constrains.segment_sig.find(uv_sig) != constrains.segment_sig.end()) {
            constrains.segment_sig[uv_sig] = true;
        }
        if (constrains.segment_sig.find(uw_sig) != constrains.segment_sig.end()) {
            constrains.segment_sig[uw_sig] = true;
        }
        if (constrains.segment_sig.find(vw_sig) != constrains.segment_sig.end()) {
            constrains.segment_sig[vw_sig] = true;
        }
    }
    while (1) {
        std::cout << "3" << std::endl;
        std::unordered_set<std::string> missing_segment;
        for (auto &seg : constrains.segment_sig) {
            if (!seg.second) {
                missing_segment.insert(seg.first);
                Segment *segment = constrain_edge[seg.first];
                int u = segment->vertex[0]->idx;
                int v = segment->vertex[1]->idx;
                Eigen::Vector3f center = (vertex_map[u]->pos + vertex_map[v]->pos) / 2.0;
                float dimeter = (vertex_map[u]->pos - vertex_map[v]->pos).norm();
                float max_radius = std::numeric_limits<float>::lowest();
                int ref_v = -1;
                for (auto &vert : vertex_map) {
                    if (vert.second->idx != u && vert.second->idx != v) {
                        if ((vert.second->pos - center).norm() < dimeter / 2.0) {
                            Eigen::Vector3f a = (vertex_map[u]->pos - vert.second->pos).normalized();
                            Eigen::Vector3f b = (vertex_map[v]->pos - vert.second->pos).normalized();
                            float sin_c = a.cross(b).norm();
                            float _2R = dimeter / sin_c;
                            if (_2R > max_radius) {
                                ref_v = vert.second->idx;
                                max_radius = _2R;
                            }
                        }
                    }
                }
                if (ref_v == -1) {
                    std::cout << "should exist a point" << std::endl;
                } else {
                    reference_point[seg.first] = ref_v;
                }
            }
        }
        std::cout << "4" << std::endl;
        if (!missing_segment.size())
            break;
        while (missing_segment.size()) {
            std::string sig = *missing_segment.begin();
            missing_segment.erase(sig);
            Eigen::Vector3f ei = constrain_edge[sig]->vertex[0]->pos;
            Eigen::Vector3f ej = constrain_edge[sig]->vertex[1]->pos;
            Eigen::Vector3f new_pos;
            int index = points.size() + 4;
            int ref_p = reference_point[sig];
            std::string iv = Segment::segmentSignature(index, constrain_edge[sig]->vertex[0]->idx);
            std::string vj = Segment::segmentSignature(index, constrain_edge[sig]->vertex[1]->idx);
            if (sgement_type[sig] == 1) {
                if ((vertex_map[ref_p]->pos - ei).norm() < constrain_edge[sig]->length / 2.0) {
                    float radius = (vertex_map[ref_p]->pos - ei).norm();
                    new_pos = ei + radius * (ej - ei).normalized();
                } else if ((vertex_map[ref_p]->pos - ej).norm() < constrain_edge[sig]->length / 2.0) {
                    float radius = (vertex_map[ref_p]->pos - ej).norm();
                    new_pos = ej + radius * (ei - ej).normalized();
                } else {
                    new_pos = (ei + ej) / 2.0;
                }
                sgement_type[iv] = 1;
                sgement_type[vj] = 1;
            } else if (sgement_type[sig] == 2) {
                int orig_acute = original_acute_vertex[constrain_edge[sig]->vertex[0]->idx];
                Eigen::Vector3f ek = vertex_map[orig_acute]->pos;
                float radius = (vertex_map[ref_p]->pos - ek).norm();
                new_pos = ek + radius * (ej - ei).normalized();
                float vej = (ej - new_pos).norm();
                float vp = (vertex_map[ref_p]->pos - new_pos).norm();
                if (vej < vp) {
                    float eiv = (ei - new_pos).norm();
                    if (vp < eiv / 2.0) {
                        radius = (ek - ei).norm() + eiv - vp;
                        new_pos = ek + radius * (ej - ei).normalized();
                    } else {
                        radius = (ek - ei).norm() + eiv / 2.0;
                        new_pos = ek + radius * (ej - ei).normalized();
                    }
                }
                sgement_type[iv] = 2;
                sgement_type[vj] = 2;
                original_acute_vertex[index] = constrain_edge[sig]->vertex[0]->idx;
            }
            constrains.segment_sig.erase(sig);
            constrains.segment_sig[iv] = false;
            constrains.segment_sig[vj] = false;
            points.emplace_back(new_pos);
            addVertex(index, new_pos);
            constrain_edge[iv] = new Segment(constrain_edge[sig]->vertex[0], vertex_map[index]);
            constrain_edge[vj] = new Segment(vertex_map[index], constrain_edge[sig]->vertex[1]);
            delete constrain_edge[sig];
            constrain_edge.erase(sig);
            if (!ghost_tetra.size() && outsideTriangulation(index)) {
                std::cout << "outside: " << index << std::endl;
            } else {
                std::cout << "insert: " << index << std::endl;
                insertVertex(index);
            }
        }
        for (auto it = unique_facet.begin(); it != unique_facet.end(); ++it) {
            int u = it->second->pos_facet->vertex[0]->idx;
            int v = it->second->pos_facet->vertex[1]->idx;
            int w = it->second->pos_facet->vertex[2]->idx;
            std::string uv_sig = Segment::segmentSignature(u, v);
            std::string uw_sig = Segment::segmentSignature(u, w);
            std::string vw_sig = Segment::segmentSignature(v, w);
            if (constrains.segment_sig.find(uv_sig) != constrains.segment_sig.end()) {
                constrains.segment_sig[uv_sig] = true;
            }
            if (constrains.segment_sig.find(uw_sig) != constrains.segment_sig.end()) {
                constrains.segment_sig[uw_sig] = true;
            }
            if (constrains.segment_sig.find(vw_sig) != constrains.segment_sig.end()) {
                constrains.segment_sig[vw_sig] = true;
            }
        }
    }
    std::cout << "end" << std::endl;
}

void Delaunay3D::degeneracyRemove() {}

void Delaunay3D::facetRecovery() {}

void Delaunay3D::operator<<(PolygonMesh &mesh) {
    std::unordered_map<int, HalfEdgeVertex *> &vertices = mesh.getVertices();
    std::vector<std::vector<int>> &faces_index = mesh.getFaceIndex();
    std::unordered_map<int, int> index_map;
    int index = 4;
    for (auto it = vertices.begin(); it != vertices.end(); ++it) {
        points.emplace_back(it->second->position);
        index_map[it->first] = index++;
        constrains.vertices[index_map[it->first]] = false;
        vertex_acute[index_map[it->first]] = false;
    }
    tetrahedralize();
    for (auto &f_index : faces_index) {
        std::vector<int> vids;
        for (auto &vid : f_index) {
            vids.emplace_back(index_map[vid]);
        }
        std::string v01 = Segment::segmentSignature(vids[0], vids[1]);
        std::string v02 = Segment::segmentSignature(vids[0], vids[2]);
        std::string v12 = Segment::segmentSignature(vids[1], vids[2]);
        if (constrain_edge.find(v01) == constrain_edge.end()) {
            constrain_edge[v01] = new Segment(vertex_map[vids[0]], vertex_map[vids[1]]);
            constrains.segment_sig[v01] = false;
        }
        if (constrain_edge.find(v02) == constrain_edge.end()) {
            constrain_edge[v02] = new Segment(vertex_map[vids[0]], vertex_map[vids[2]]);
            constrains.segment_sig[v02] = false;
        }
        if (constrain_edge.find(v12) == constrain_edge.end()) {
            constrain_edge[v12] = new Segment(vertex_map[vids[1]], vertex_map[vids[2]]);
            constrains.segment_sig[v12] = false;
        }
        std::string signature;
        std::sort(vids.begin(), vids.end());
        for (auto val : vids) {
            signature += std::to_string(val) + "_";
        }
        constrains.facet_sig[signature] = false;
    }
    segmentRecovery();
    std::unordered_set<int> shell_tetra;
    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
        for (int i = 0; i < 4; ++i) {
            int v_id = it->second->vertex[i]->idx;
            if (v_id == 0 || v_id == 1 || v_id == 2 || v_id == 3) {
                shell_tetra.insert(it->first);
                break;
            }
        }
    }
    for (auto it = shell_tetra.begin(); it != shell_tetra.end(); ++it) {
        deleteTetrahedron(*it);
    }
    /*std::unordered_set<int> shell_tetra;
    for (auto it = tetra.begin(); it != tetra.end();) {
        bool exist = false;
        for (int i = 0; i < 4; ++i) {
            std::array<Eigen::Vector3f, 4> te{it->second->vertex[i]->pos, it->second->facet[i]->vertex[0]->pos,
                                              it->second->facet[i]->vertex[1]->pos,
                                              it->second->facet[i]->vertex[2]->pos};
            if (orientND(te) < 0) {
                exist = true;
                deleteTetrahedron((it++)->first);
                break;
            }
        }
        if (!exist)
            ++it;
    }*/
    prepareRenderBuffer();
}

void Delaunay3D::render(Camera *camera) {
    GLuint VAO, VBO, EBO;
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    edge_shader.shaderBind();
    edge_shader.SetUniformLocation(camera->projection().data(), render::UniformType::Matrix4, 1, "projection");
    edge_shader.SetUniformLocation(model.data(), render::UniformType::Matrix4, 1, "model");
    edge_shader.SetUniformLocation(camera->view().data(), render::UniformType::Matrix4, 1, "view");

    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat), vertex_buffer.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void *)(3 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(1);
    VernonOpenGLBackend.glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void *)(6 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(2);

    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, edge_element_buffer.size() * sizeof(int),
                                     edge_element_buffer.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINES, edge_element_buffer.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    edge_shader.shaderRelease();

    face_shader.shaderBind();
    face_shader.SetUniformLocation(camera->projection().data(), render::UniformType::Matrix4, 1, "projection");
    face_shader.SetUniformLocation(model.data(), render::UniformType::Matrix4, 1, "model");
    face_shader.SetUniformLocation(camera->view().data(), render::UniformType::Matrix4, 1, "view");
    Eigen::Vector3f ambient_color = Eigen::Vector3f(0.005, 0.005, 0.005);
    Eigen::Vector3f diffuse_color = Eigen::Vector3f(0.5, 0.5, 0.5);
    Eigen::Vector3f specular_color = Eigen::Vector3f(0.7937, 0.7937, 0.7937);
    face_shader.SetUniformLocation(ambient_color.data(), render::UniformType::Vector3, 1, "ka");
    face_shader.SetUniformLocation(diffuse_color.data(), render::UniformType::Vector3, 1, "kd");
    face_shader.SetUniformLocation(camera->position().data(), render::UniformType::Vector3, 1, "cameraPos");
    face_shader.SetUniformLocation(camera->direction().data(), render::UniformType::Vector3, 1, "lightDir");

    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat), vertex_buffer.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void *)(3 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(1);
    VernonOpenGLBackend.glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 9 * sizeof(float), (void *)(6 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(2);

    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, face_element_buffer.size() * sizeof(int),
                                     face_element_buffer.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, face_element_buffer.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    face_shader.shaderRelease();
}

void Delaunay3D::refineTetrahedralize() {}

void Delaunay3D::addVertex(int idx, const Eigen::Vector3f &v) { vertex_map[idx] = new Vertex{v, idx}; }
// 0,1,2 3   1,3,2,0   3,1,0,2  2,3,0,1
int Delaunay3D::addTetrahedron(const std::array<int, 4> &vertex) {
    int idx = utils::firstMissingNonNegative(tetrahedral_idx);
    OrientFacet *facets[4];
    Vertex *vertex_of_facet[4];
    int faces_index[4][4] = {{0, 1, 2, 3}, {1, 3, 2, 0}, {3, 1, 0, 2}, {2, 3, 0, 1}};
    for (int i = 0; i < 4; ++i) {
        Vertex *u = vertex_map[vertex[faces_index[i][0]]];
        Vertex *v = vertex_map[vertex[faces_index[i][1]]];
        Vertex *w = vertex_map[vertex[faces_index[i][2]]];
        vertex_of_facet[i] = vertex_map[vertex[faces_index[i][3]]];
        // std::array<Eigen::Vector3f, 4> vv{vertex_map[vertex[faces_index[i][3]]]->pos, u->pos, v->pos, w->pos};
        // if (orientND<float, 3>(vv) < 0)
        //    std::cout << "orient=" << orientND<float, 3>(vv) << std::endl;
        OrientFacet *pos_facet = new OrientFacet(u, v, w);
        // std::cout << "pos face sig=" << pos_facet->signature << std::endl;
        if (orient_facet.find(pos_facet->signature) != orient_facet.end()) {
            if (orient_facet[pos_facet->signature]->tedtra) {
                std::cout << "depulicate face, add failed" << std::endl;
                delete pos_facet;
                return -1;
            } else {
                facets[i] = orient_facet[pos_facet->signature];
                delete pos_facet;
                // std::cout<<"existed facet="<<facets[i]<<std::endl;
                continue;
            }
        }
        OrientFacet *neg_facet = new OrientFacet(w, v, u);
        // std::cout << "neg face sig=" << neg_facet->signature << std::endl;
        Facet *facet = new Facet(pos_facet, neg_facet);
        // std::cout << "face sig=" << facet->signature << std::endl;
        unique_facet[facet->signature] = facet;
        orient_facet[pos_facet->signature] = pos_facet;
        orient_facet[neg_facet->signature] = neg_facet;
        pos_facet->pair = neg_facet;
        neg_facet->pair = pos_facet;
        facets[i] = pos_facet;
        // std::cout<<"facet="<<facets[i]<<std::endl;
    }
    // std::cout << "tetra id=" << idx << std::endl;
    tetrahedral_idx.insert(idx);
    tetra[idx] = new Tetrahedral(idx, vertex_of_facet, facets);
    return idx;
}

void Delaunay3D::deleteTetrahedron(int idx) {
    std::vector<Facet *> bond_facets;
    for (int i = 0; i < 4; ++i) {
        tetra[idx]->facet[i]->tedtra = nullptr;
        if (tetra[idx]->facet[i]->pair->tedtra == nullptr) {
            // boundry tetra
            bond_facets.emplace_back(tetra[idx]->facet[i]->unique_facet);
        }
    }
    for (auto &bf : bond_facets) {
        std::string uniqe_sig = bf->signature;
        std::string pos_sig = bf->pos_facet->signature;
        std::string neg_sig = bf->neg_facet->signature;
        delete unique_facet[uniqe_sig];
        delete orient_facet[pos_sig];
        delete orient_facet[neg_sig];
        unique_facet.erase(uniqe_sig);
        orient_facet.erase(pos_sig);
        orient_facet.erase(neg_sig);
    }
    delete tetra[idx];
    tetra.erase(idx);
}

void Delaunay3D::updateBoundry() {
    boundry.clear();
    for (auto it = orient_facet.begin(); it != orient_facet.end(); ++it) {
        if (it->second->tedtra == nullptr)
            boundry[it->first] = it->second;
    }
}

int Delaunay3D::adjacentVertex(int facet_id) { return 0; }

int Delaunay3D::adjacentFacet(int vertex_id) { return 0; }

} // namespace Delaunay
} // namespace geometry
} // namespace vernon
