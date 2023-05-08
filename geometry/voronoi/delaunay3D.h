#ifndef DELAUNAY_3D_H
#define DELAUNAY_3D_H

#include "geometry/mesh/tetrahedral_mesh.h"

namespace Vernon {
namespace Delaunay {

template <typename T, int DIM> T orientND(const std::array<Eigen::Vector<T, DIM>, DIM + 1> &vertex) {
    Eigen::Matrix<T, DIM, DIM> A;
    for (int i = 0; i < DIM; ++i) {
        for (int j = 0; j < DIM; ++j) {
            A(i, j) = vertex[i](j) - vertex[DIM](j);
        }
    }
    return A.determinant();
}

template <typename T, int DIM>
T inHyperSphereND(const std::array<Eigen::Vector<T, DIM>, DIM + 1> &vertex, const Eigen::Vector<T, DIM> &test_vertex) {
    Eigen::Matrix<T, DIM + 1, DIM + 1> A;
    for (int i = 0; i < DIM + 1; ++i) {
        T square_sum = 0;
        for (int j = 0; j < DIM + 1; ++j) {
            if (j < DIM) {
                A(i, j) = vertex[i](j) - test_vertex(j);
                square_sum += A(i, j) * A(i, j);
            } else
                A(i, j) = square_sum;
        }
    }
    return A.determinant();
}

struct PLC {
    std::vector<std::pair<Eigen::Vector3f, Eigen::Vector3f>> edges;
    std::vector<std::vector<Eigen::Vector3f>> holes;
};

class Delaunay3D {
public:
    /*template <typename Iterator, typename GetVal>
    Delaunay3D(Iterator begin, Iterator end, GetVal get_val) {
        std::array<Eigen::Vector3f, 4> first_tetra;
        int index = 0;
        for (Iterator it = begin; it != end; ++it) {
            if (index < 4)
                first_tetra[index++] = get_val(it);
            if (index == 4 && orientND(first_tetra) < 0) {
                points.emplace_back(first_tetra[3]);
                points.emplace_back(first_tetra[2]);
                points.emplace_back(first_tetra[1]);
                points.emplace_back(first_tetra[0]);
                index = 5;
            } else {
                points.emplace_back(first_tetra[0]);
                points.emplace_back(first_tetra[1]);
                points.emplace_back(first_tetra[2]);
                points.emplace_back(first_tetra[3]);
                index = 5;
            }
            if (index > 4) {
                points.emplace_back(get_val(it));
            }
        }
    }
    template <typename Iterator>
    Delaunay3D(Iterator begin, Iterator end): Delaunay3D(begin, end, [](auto it) { return *it; })  {}*/
    Delaunay3D(std::vector<Eigen::Vector3f>::iterator begin, std::vector<Eigen::Vector3f>::iterator end) {
        std::array<Eigen::Vector3f, 4> first_tetra;
        int index = 0;
        for (auto it = begin; it != end; ++it) {
            if (index < 4)
                first_tetra[index++] = *it;
            if (index == 4 && orientND(first_tetra) < 0) {
                points.emplace_back(first_tetra[3]);
                points.emplace_back(first_tetra[2]);
                points.emplace_back(first_tetra[1]);
                points.emplace_back(first_tetra[0]);
                index = 5;
            } else {
                points.emplace_back(first_tetra[0]);
                points.emplace_back(first_tetra[1]);
                points.emplace_back(first_tetra[2]);
                points.emplace_back(first_tetra[3]);
                index = 5;
            }
            if (index > 4) {
                points.emplace_back(*it);
            }
        }
    }

    void setConstrain();
    void tetrahedralize();
    void render();
    void refineTetrahedralize();

private:
    float inSphere(int t_id, const Eigen::Vector3f &u);
    void addVertex(int idx, const Eigen::Vector3f &v);
    bool outsideDelaunay(const Eigen::Vector3f &u);
    int addTetrahedron(const std::array<int, 4> &vertex);
    void addGhostTetrahedron(int idx);
    void deleteTetrahedron(int idx);
    void insertVertex(int v_id);
    void updateBoundry();
    void insertVertex3D(const Eigen::Vector3f &u, const Eigen::Vector3f &v, const Eigen::Vector3f &w,
                        const Eigen::Vector3f &x, const Eigen::Vector3f &y);
    void considerTetrahedron(const Eigen::Vector3f &u, const Eigen::Vector3f &v, const Eigen::Vector3f &w,
                             const Eigen::Vector3f &x);
    int adjacentVertex(int facet_id);
    int adjacentFacet(int vertex_id);
    std::vector<Eigen::Vector3f> points;
    std::unordered_map<int, Vertex *> vertex_map;
    std::unordered_map<std::string, OrientFacet *> orient_facet;
    std::unordered_map<std::string, Facet *> unique_facet;
    std::unordered_map<int, Tetrahedral *> tetra;
    std::unordered_map<int, bool> ghost_tetra;
    std::unordered_set<int> bad_tetra;
    std::unordered_map<std::string, OrientFacet *> boundry;
    PLC constrains;
    std::shared_ptr<TetrahedralMesh> delaunay_mesh;
    std::shared_ptr<TetrahedralMesh> voronoi_mesh;
    std::unordered_set<int> vertex_idx;
    std::unordered_set<int> segment_idx;
    std::unordered_set<int> tetrahedral_idx;
};

} // namespace Delaunay

} // namespace Vernon

#endif
