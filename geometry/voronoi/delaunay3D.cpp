#include "delaunay3D.h"

namespace Vernon {
namespace Delaunay {

void Delaunay3D::setConstrain() {}

float Delaunay3D::inSphere(int t_id, const Eigen::Vector3f &u) {
    if (ghost_tetra.find(t_id) == ghost_tetra.end()) {
        // in 3d shpere
        return inHyperSphereND<float, 3>(
            std::array<Eigen::Vector3f, 4>{tetra[t_id]->vertex[0]->pos, tetra[t_id]->vertex[1]->pos,
                                           tetra[t_id]->vertex[2]->pos, tetra[t_id]->vertex[3]->pos},
            u);
    } else {
        // in hyperplane or on facet circle
        return tetra[t_id]->facet[0]->distance(u);
    }
}

void Delaunay3D::insertVertex(int v_id) {
    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
        if (inSphere(it->first, vertex_map[v_id]->pos) > 0) {
            bad_tetra.insert(it->first);
        }
    }
    std::unordered_set<std::string> facet_id;
    for (auto it = bad_tetra.begin(); it != bad_tetra.end(); ++it) {
        for (int i = 0; i < 4; ++i) {
            Tetrahedral *opposite_tetra = tetra[*it]->facet[i]->pair->tedtra;
            if (opposite_tetra) {
                int t_id = tetra[*it]->facet[i]->pair->tedtra->tetra_id;
                if (bad_tetra.find(t_id) == bad_tetra.end())
                    facet_id.insert(tetra[*it]->facet[i]->pair->signature);
            } else {
                facet_id.insert(tetra[*it]->facet[i]->pair->signature);
            }
        }
    }
    for (auto it = bad_tetra.begin(); it != bad_tetra.end(); ++it) {
        deleteTetrahedron(*it);
        if (ghost_tetra.find(*it) != ghost_tetra.end())
            ghost_tetra.erase(*it);
    }
    for (auto it = facet_id.begin(); it != facet_id.end(); ++it) {
        std::array<int, 4> idx{orient_facet[*it]->vertex[0]->idx, orient_facet[*it]->vertex[1]->idx,
                               orient_facet[*it]->vertex[2]->idx, v_id};
        addTetrahedron(idx);
    }
    updateBoundry();
}

bool Delaunay3D::outsideDelaunay(const Eigen::Vector3f &u) {
    bool outside = false;
    for (auto it = boundry.begin(); it != boundry.end(); ++it) {
        if (orientND<float, 3>(std::array<Eigen::Vector3f, 4>{it->second->vertex[0]->pos, it->second->vertex[1]->pos,
                                                              it->second->vertex[2]->pos, u}) > 0) {
            outside = true;
            break;
        }
    }
    return outside;
}

void Delaunay3D::addGhostTetrahedron(int idx) {
    for (auto it = boundry.begin(); it != boundry.end(); ++it) {
        std::array<int, 4> v_ids;
        v_ids[0] = it->second->vertex[2]->idx;
        v_ids[1] = it->second->vertex[1]->idx;
        v_ids[2] = it->second->vertex[0]->idx;
        v_ids[3] = idx;
        int t_id = addTetrahedron(v_ids);
        ghost_tetra[t_id] = true;
    }
    updateBoundry();
}

void Delaunay3D::tetrahedralize() {
    if (points.size() < 4)
        return;
    // delaunay_mesh = std::make_shared<TetrahedralMesh>();
    addVertex(0, points[0]);
    addVertex(1, points[1]);
    addVertex(2, points[2]);
    addVertex(3, points[3]);
    std::array<int, 4> vert{0, 1, 2, 3};
    addTetrahedron(vert);
    updateBoundry();
    for (int i = 4; i < points.size(); ++i) {
        addVertex(i, points[i]);
        if (outsideDelaunay(points[i])) {
            addGhostTetrahedron(i);
        } else {
            insertVertex(i);
        }
    }
    for (auto it = tetra.begin(); it != tetra.end(); ++it) {
        std::cout << "tetra idx=" << it->first << std::endl;
        std::cout << "vertex idx=" << it->second->vertex[0]->idx << std::endl;
        std::cout << "vertex idx=" << it->second->vertex[1]->idx << std::endl;
        std::cout << "vertex idx=" << it->second->vertex[2]->idx << std::endl;
        std::cout << "vertex idx=" << it->second->vertex[3]->idx << std::endl;
    }
}

void Delaunay3D::insertVertex3D(const Eigen::Vector3f &u, const Eigen::Vector3f &v, const Eigen::Vector3f &w,
                                const Eigen::Vector3f &x, const Eigen::Vector3f &y) {
    considerTetrahedron(u, x, w, v);
    considerTetrahedron(u, y, v, w);
    considerTetrahedron(u, v, y, x);
    considerTetrahedron(u, w, x, y);
}

void Delaunay3D::considerTetrahedron(const Eigen::Vector3f &u, const Eigen::Vector3f &v, const Eigen::Vector3f &w,
                                     const Eigen::Vector3f &x) {
    //    int t_id = adjacentVertex(f_id);
    //    Eigen::Vector3f y;
    //    if (t_id != -1) {
    //        if (inHyperSphereND<float, 3>(std::array<Eigen::Vector3f, 4>{u, v, w, x}, y) > 0) {
    //            deleteTetrahedron(v, w, x, y);
    //            considerTetrahedron(u, v,w, y);
    //            considerTetrahedron(u,w, x, y);
    //            considerTetrahedron(u, x, v, y);
    //        } else
    //            addTetrahedron(u, v, w, x);
    //    }
}

void Delaunay3D::render() {}

void Delaunay3D::refineTetrahedralize() {}

void Delaunay3D::addVertex(int idx, const Eigen::Vector3f &v) { vertex_map[idx] = new Vertex{v, idx}; }

int Delaunay3D::addTetrahedron(const std::array<int, 4> &vertex) {
    int idx = firstMissingNonNegative(tetrahedral_idx);
    tetrahedral_idx.insert(idx);
    OrientFacet *facets[4];
    for (int i = 0; i < 4; ++i) {
        Vertex *u = vertex_map[vertex[i]];
        Vertex *v = vertex_map[vertex[(i + 1) % 4]];
        Vertex *w = vertex_map[vertex[(i + 2) % 4]];
        OrientFacet *pos_facet = new OrientFacet(u, v, w);
        if (orient_facet.find(pos_facet->signature) != orient_facet.end()) {
            if (orient_facet[pos_facet->signature]->tedtra) {
                std::cout << "depulicate face, add failed" << std::endl;
                delete pos_facet;
                return -1;
            } else {
                delete pos_facet;
                facets[i] = orient_facet[pos_facet->signature];
                continue;
            }
        }
        OrientFacet *neg_facet = new OrientFacet(w, v, u);
        Facet *facet = new Facet(pos_facet, neg_facet);
        unique_facet[facet->signature] = facet;
        orient_facet[pos_facet->signature] = pos_facet;
        orient_facet[neg_facet->signature] = neg_facet;
        pos_facet->pair = neg_facet;
        facets[i] = pos_facet;
    }
    tetra[idx] = new Tetrahedral(idx, facets);
    return idx;
}

void Delaunay3D::deleteTetrahedron(int idx) {
    for (int i = 0; i < 4; ++i) {
        tetra[idx]->facet[i]->tedtra = nullptr;
    }
    delete tetra[idx];
    tetra.erase(idx);
}

void Delaunay3D::updateBoundry() {
    for (auto it = orient_facet.begin(); it != orient_facet.end(); ++it) {
        if (it->second->tedtra == nullptr)
            boundry[it->first] = it->second;
    }
}

int Delaunay3D::adjacentVertex(int facet_id) {}

int Delaunay3D::adjacentFacet(int vertex_id) {}

} // namespace Delaunay

} // namespace Vernon
