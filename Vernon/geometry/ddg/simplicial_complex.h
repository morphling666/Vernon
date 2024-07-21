#pragma once

#include <array>
#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace Vernon {
namespace Geometry {

using SimplexDegree = int;
using SimplexIndex = size_t;

class Simplex {
public:
    using VertexSet = std::set<size_t>;
    Simplex() : _degree(-1) {}
    Simplex(const VertexSet &vertices) : _vertices(vertices) { _degree = _vertices.size() - 1; }
    void insert(SimplexIndex index) {
        if (!_vertices.count(index)) {
            _vertices.insert(index);
            _degree += 1;
        }
    }
    void remove(SimplexIndex index) {
        if (_vertices.count(index)) {
            _vertices.erase(index);
            _degree -= 1;
        }
    }
    bool operator==(const Simplex &other) const { return (_vertices == other._vertices); }
    bool contain(const Simplex &other) const {
        for (auto &v : other.vertices()) {
            if (!_vertices.count(v))
                return false;
        }
        return true;
    }
    std::optional<SimplexDegree> degree() const {
        if (_degree == -1)
            return std::nullopt;
        return _degree;
    }

    const VertexSet &vertices() const { return _vertices; }
    friend std::ostream &operator<<(std::ostream &o, const Simplex &simplex) {
        o << "simplex vertex:";
        for (auto &v : simplex._vertices) {
            o << " " << v;
        }
        o << std::endl;
        return o;
    }

private:
    SimplexDegree _degree;
    VertexSet _vertices;
};

struct SimplexHasher {
    std::size_t operator()(const Simplex &k) const {
        size_t hash_val = 0;
        for (auto &v : k.vertices()) {
            hash_val ^= std::hash<size_t>()(v);
        }
        return hash_val;
    }
};

class SimplexSet {
public:
    using SimplexIterator = std::unordered_set<Simplex, SimplexHasher>::iterator;
    using SimplexConstIterator = std::unordered_set<Simplex, SimplexHasher>::const_iterator;
    SimplexSet() {}
    SimplexSet(const Simplex &simplex) { insert(simplex); }
    SimplexSet operator+(const SimplexSet &simplex_set) const {
        SimplexSet s = *this;
        s.insert(simplex_set);
        return s;
    }
    SimplexSet &operator+=(const SimplexSet &simplex_set) {
        insert(simplex_set);
        return *this;
    }
    SimplexSet operator-(const SimplexSet &simplex_set) const {
        SimplexSet s = *this;
        s.remove(simplex_set);
        return s;
    }
    SimplexSet &operator-=(const SimplexSet &simplex_set) {
        remove(simplex_set);
        return *this;
    }
    void insert(const Simplex &simplex) {
        if (simplex.degree().has_value()) {
            simplexes.insert(simplex);
            SimplexDegree degree = simplex.degree().value();
            if (degree_to_simplex.size() <= degree)
                degree_to_simplex.resize(degree + 1);
            degree_to_simplex[degree].insert(&(*simplexes.find(simplex)));
        }
    }
    void insert(const SimplexSet &simplex_set) {
        for (auto &simplex : simplex_set.simplexes) {
            insert(simplex);
        }
    }
    void remove(const Simplex &simplex) {
        auto it = simplexes.find(simplex);
        if (it != simplexes.end()) {
            int degree = it->degree().value();
            degree_to_simplex[degree].erase(&(*it));
            simplexes.erase(it);
            if (!degree_to_simplex[degree].size()) {
                // refresh degree_to_simplex
                int max_degree = -1;
                for (int i = degree_to_simplex.size() - 1; i >= 0; --i) {
                    if (degree_to_simplex[i].size()) {
                        max_degree = i;
                        break;
                    }
                }
                if (max_degree != maxDegree())
                    degree_to_simplex.resize(max_degree + 1);
            }
        }
    }
    void remove(const SimplexSet &simplex_set) {
        for (auto &simplex : simplex_set.simplexes) {
            remove(simplex);
        }
    }
    bool contain(const Simplex &simplex) const { return simplexes.count(simplex); }
    // Begin iterator
    SimplexIterator begin() { return simplexes.begin(); }
    // End iterator
    SimplexIterator end() { return simplexes.end(); }
    // Begin iterator
    SimplexConstIterator begin() const { return simplexes.begin(); }
    // End iterator
    SimplexConstIterator end() const { return simplexes.end(); }

    bool isSimplicialComplex() const {
        for (auto &simplex : simplexes) {
            for (auto &pf : properFaces(simplex)) {
                if (!simplexes.count(pf))
                    return false;
            }
        }
        return true;
    }
    std::optional<SimplexDegree> isPureSimplicialComplex() const {
        SimplexDegree max_degree = maxDegree();
        if (max_degree == -1 || !isSimplicialComplex())
            return std::nullopt;
        // std::cout<<"max_degree="<<max_degree<<std::endl;
        for (auto &simplex : simplexes) {
            // std::cout<<"simplex="<<simplex<<std::endl;
            for (auto &it : degree_to_simplex[max_degree]) {
                // std::cout<<"max simplex="<<*it<<std::endl;
                if (!it->contain(simplex))
                    return std::nullopt;
            }
        }
        return max_degree;
    }
    SimplexSet simplexesWithDegree(SimplexDegree degree) const {
        SimplexSet simplex_set;
        if (maxDegree() >= degree) {
            for (auto simplex : degree_to_simplex[degree]) {
                simplex_set.insert(*simplex);
            }
        }
        return simplex_set;
    }
    size_t size() const { return simplexes.size(); }
    static SimplexSet properFaces(const Simplex &simplex) {
        SimplexDegree degree = simplex.degree().value();
        SimplexSet simplex_set;
        for (SimplexDegree i = 0; i < degree; ++i) {
            simplex_set.insert(properFaceWithDegree(simplex, i));
        }
        return simplex_set;
    }
    // Function to generate all subsets of a specific degree
    static SimplexSet properFaceWithDegree(const Simplex &simplex, int degree) {
        SimplexSet simplex_set;
        if (simplex.degree() <= degree)
            return simplex_set;
        std::vector<size_t> nums(simplex.vertices().begin(), simplex.vertices().end());
        Simplex current;
        properFaceHelper(nums, 0, degree, current, simplex_set);
        return simplex_set;
    }
    friend std::ostream &operator<<(std::ostream &o, const SimplexSet &simplex_set) {
        o << "simplex set:" << std::endl;
        for (auto &simplex : simplex_set.simplexes) {
            o << simplex;
        }
        o << "max simplex degree: " << simplex_set.maxDegree() << std::endl;
        return o;
    }
    SimplexDegree maxDegree() const { return static_cast<int>(degree_to_simplex.size()) - 1; }

protected:
    using SimplexPointer = const Simplex *;
    // Recursive helper function to generate subsets
    static void properFaceHelper(const std::vector<size_t> &nums, int index, int degree, Simplex &current,
                                 SimplexSet &result) {
        // If the current subset's size equals the degree, add it to the result
        if (current.degree() == degree) {
            result.insert(current);
            return;
        }

        // Return if the end of the array is reached
        if (index == nums.size())
            return;

        // Include current number in subset and move to next number
        current.insert(nums[index]);
        properFaceHelper(nums, index + 1, degree, current, result);

        // Exclude current number from subset and move to next number
        current.remove(nums[index]);
        properFaceHelper(nums, index + 1, degree, current, result);
    }
    std::unordered_set<Simplex, SimplexHasher> simplexes;
    std::vector<std::unordered_set<SimplexPointer>> degree_to_simplex;
};

// Adjacent Matrix Implementation
// degree = 0: vertex, degree = 1: edge, degree = 2: face
// dimension=n, nd vector of position
// a collection of simplices K is a simplicial complex if for every simplex
// σ ∈ K, every face σ' ⊆ σ is also contained in K.
template <int Degree, int Dimension> class AbstractSimplicialComplex {
public:
    AbstractSimplicialComplex() {}
    AbstractSimplicialComplex(const SimplexSet &simplex_set) {
        if (simplex_set.isSimplicialComplex() && simplex_set.maxDegree() == Degree) {
            for (int i = 0; i <= Degree; ++i) {
                simplexes[i] = simplex_set.simplexesWithDegree(i);
                simplex_num[i] = simplexes[i].size();
                std::cout << "num:" << simplex_num[i] << std::endl;
                int j = 0;
                for (auto &simplex : simplexes[i]) {
                    if (!i) {
                        // direct use simplex vertex id
                        simplex_id[simplex] = *simplex.vertices().begin();
                    } else {
                        simplex_id[simplex] = j;
                        ++j;
                    }
                    std::cout << "simplex:" << simplex << ",id:" << simplex_id[simplex] << std::endl;
                }
            }
            buildAdjacentMatrix();
        }
    }
    // star(S) is the collection of all simplices in K that contain any simplex in S.
    SimplexSet star(const SimplexSet &simplex_set) {
        SimplexSet start_set;
        for (auto simplex : simplex_set) {
            int degree = simplex.degree().value();
            for (int i = degree; i <= Degree; ++i) {
                for (auto s : simplexes[i]) {
                    if (s.contain(simplex)) {
                        start_set.insert(s);
                    }
                }
            }
        }
        return start_set;
    }
    // closure(S) is the smallest (i.e., fewest elements) subcomplex of K that contains S.
    SimplexSet closure(const SimplexSet &simplex_set) {
        SimplexSet closure_set;
        for (auto simplex : simplex_set) {
            int degree = simplex.degree().value();
            closure_set.insert(simplex);
            for (int i = 0; i < degree; ++i) {
                for (auto pf : SimplexSet::properFaceWithDegree(simplex, i)) {
                    closure_set.insert(pf);
                }
            }
        }
        return closure_set;
    }
    // link(S) = closure(star(S)) \ star(closure(S))
    SimplexSet link(const SimplexSet &simplex_set) { return closure(star(simplex_set)) - star(closure(simplex_set)); }
    // boundary(K') of a pure k-subcomplex K' ⊆ K which is the closure of the set of all
    // simplices σ that are proper faces of exactly one simplex of K'.
    SimplexSet boundry(const SimplexSet &simplex_set) {
        SimplexSet boundry_set;
        // simplex_set should be a pure k-subcomplex
        if (!simplex_set.isPureSimplicialComplex().has_value())
            return boundry_set;
        std::unordered_map<Simplex, int, SimplexHasher> contains_counter;
        for (auto simplex : simplex_set) {
            int degree = simplex.degree().value();
            for (int i = 0; i < degree; ++i) {
                for (auto &pf : SimplexSet::properFaceWithDegree(simplex, i)) {
                    if (contains_counter.count(pf)) {
                        contains_counter[pf] += 1;
                    } else {
                        contains_counter[pf] = 1;
                    }
                }
            }
        }
        for (auto counter : contains_counter) {
            if (counter.second == 1) {
                boundry_set.insert(counter.first);
            }
        }
        return boundry_set;
    }
    // interior(K') = K' \ bd(K') is then everything but the boundary
    SimplexSet interior(const SimplexSet &simplex_set) {
        // simplex_set should be a pure k-subcomplex
        if (!simplex_set.isPureSimplicialComplex().has_value())
            return SimplexSet{};
        return simplex_set - boundry(simplex_set);
    }
    friend std::ostream &operator<<(std::ostream &o, const AbstractSimplicialComplex &simplicial_complex) {
        o << "simplicial complex degree:" << Degree << std::endl;
        for (int i = 0; i < Degree; ++i) {
            o << "A" << i << ": " << simplicial_complex.A[i] << std::endl;
        }
        return o;
    }

protected:
    void buildAdjacentMatrix() {
        for (int i = Degree; i > 0; --i) {
            buildAdjacentMatrix(i);
        }
    }
    void buildAdjacentMatrix(int degree) {
        std::vector<Eigen::Triplet<size_t>> coefficients;
        A[degree - 1].resize(simplex_num[degree], simplex_num[degree - 1]);
        for (auto &simplex : simplexes[degree]) {
            for (auto &pf : SimplexSet::properFaceWithDegree(simplex, degree - 1)) {
                coefficients.emplace_back(Eigen::Triplet<size_t>(simplex_id[simplex], simplex_id[pf], 1));
            }
        }
        A[degree - 1].setFromTriplets(coefficients.begin(), coefficients.end());
    }
    // A0 edge-vertex, A1 face-edge
    std::array<Eigen::SparseMatrix<size_t>, Degree> A;
    std::array<SimplexSet, Degree + 1> simplexes;
    std::array<size_t, Degree + 1> simplex_num;
    std::unordered_map<Simplex, int, SimplexHasher> simplex_id;
};

using SimplicialSurface2D = AbstractSimplicialComplex<2, 2>;
using SimplicialSurface3D = AbstractSimplicialComplex<2, 3>;

class TriangleMesh : public SimplicialSurface3D {
public:
    TriangleMesh();

protected:
};

} // namespace Geometry
} // namespace Vernon