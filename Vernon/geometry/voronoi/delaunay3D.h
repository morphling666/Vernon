#ifndef DELAUNAY_3D_H
#define DELAUNAY_3D_H

#include "env.h"
#include "geometry/volume_mesh/polygon_mesh.h"
#include "geometry/volume_mesh/tetrahedral_mesh.h"

#include "render/shader/shader.h"

namespace vernon {

class Camera;
namespace geometry {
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

struct PLC3D {
    std::vector<std::vector<int>> facet;
    std::vector<std::vector<int>> holes;
};

struct PiecewiseLinearComplex {
    std::unordered_map<std::string, bool> facet_sig;
    std::unordered_map<std::string, bool> segment_sig;
    std::unordered_map<int, bool> vertices;
};

class Delaunay3D {
public:
    Delaunay3D() {
        std::string vert = vernon_base_dir + "Vernon/shaders/polyhedron/default_edge.vert";
        std::string frag = vernon_base_dir + "Vernon/shaders/polyhedron/default_edge.frag";
        edge_shader.shaderInit(vert, frag);
        vert = vernon_base_dir + "Vernon/shaders/polyhedron/default_face.vert";
        frag = vernon_base_dir + "Vernon/shaders/polyhedron/default_face.frag";
        face_shader.shaderInit(vert, frag);
    }
    template <typename Iterator, typename GetVal> Delaunay3D(Iterator begin, Iterator end, GetVal get_val) {
        setPoints(begin, end, get_val);
        std::string vert = vernon_base_dir + "Vernon/shaders/polyhedron/default_edge.vert";
        std::string frag = vernon_base_dir + "Vernon/shaders/polyhedron/default_edge.frag";
        edge_shader.shaderInit(vert, frag);
        vert = vernon_base_dir + "Vernon/shaders/polyhedron/default_face.vert";
        frag = vernon_base_dir + "Vernon/shaders/polyhedron/default_face.frag";
        face_shader.shaderInit(vert, frag);
    }
    template <typename Iterator>
    Delaunay3D(Iterator begin, Iterator end) : Delaunay3D(begin, end, [](auto it) { return *it; }) {}
    template <typename Iterator, typename GetVal> void setPoints(Iterator begin, Iterator end, GetVal get_val) {
        for (Iterator it = begin; it != end; ++it) {
            points.emplace_back(get_val(it));
        }
    }
    void setConstrain(std::vector<std::vector<int>> &facet);
    void tetrahedralize();
    void operator<<(PolygonMesh &mesh);
    void render(Camera *camera);
    void refineTetrahedralize();

private:
    void giantTetrahedronImpl();
    void ghostTetrahedronImpl();
    void segmentRecovery();
    void degeneracyRemove();
    void facetRecovery();
    void prepareRenderBuffer();
    float inSphere(int t_id, const Eigen::Vector3f &u);
    bool inTetrahedron(int t_id, const Eigen::Vector3f &u);
    void addVertex(int idx, const Eigen::Vector3f &v);
    bool outsideTriangulation(int v_id);
    void recursiveFind(std::unordered_set<int> &bad_tetra, int t_id, Eigen::Vector3f &u);
    int addTetrahedron(const std::array<int, 4> &vertex);
    void addGhostTetrahedron(int idx);
    void deleteTetrahedron(int idx);
    void insertVertex(int v_id);
    void updateBoundry();
    int adjacentVertex(int facet_id);
    int adjacentFacet(int vertex_id);
    std::vector<Eigen::Vector3f> points;
    std::unordered_map<int, Vertex *> vertex_map;
    std::unordered_map<std::string, Segment *> constrain_edge;
    std::unordered_map<std::string, OrientFacet *> orient_facet;
    std::unordered_map<std::string, Facet *> unique_facet;
    std::unordered_map<int, Tetrahedral *> tetra;
    // <t_id , <v_id, orient face signature>>
    std::unordered_map<int, std::pair<int, std::string>> ghost_tetra;
    std::unordered_map<std::string, OrientFacet *> boundry;
    // PLC3D constrains;
    PiecewiseLinearComplex constrains;
    std::unordered_map<std::string, int> reference_point;
    std::unordered_map<std::string, int> sgement_type;
    std::unordered_map<int, bool> vertex_acute;
    std::unordered_map<int, int> original_acute_vertex;
    std::unordered_set<std::string> constrain_sig;
    // std::shared_ptr<TetrahedralMesh> delaunay_mesh;
    // std::shared_ptr<TetrahedralMesh> voronoi_mesh;
    std::unordered_set<int> vertex_idx;
    std::unordered_set<int> segment_idx;
    std::unordered_set<int> tetrahedral_idx;
    render::Shader edge_shader;
    render::Shader face_shader;
    std::vector<float> vertex_buffer;
    std::vector<int> edge_element_buffer;
    std::vector<int> face_element_buffer;
};

} // namespace Delaunay
} // namespace geometry
} // namespace vernon

#endif
