#include "geometry/ddg/simplicial_complex.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace Vernon::Geometry;

TEST(DDGTest, SimplicialComplex) {
    Simplex simplex(std::set<size_t>{0, 1, 2});
    std::cout << "simplex degree=" << simplex.degree().value() << std::endl;
    SimplexSet proper_face0 = SimplexSet::properFaceWithDegree(simplex, 0);
    SimplexSet proper_face1 = SimplexSet::properFaceWithDegree(simplex, 1);
    std::cout << "proper face 0:" << proper_face0 << std::endl;
    std::cout << "proper face 1:" << proper_face1 << std::endl;
    SimplexSet simplex_set;
    simplex_set.insert(simplex);
    std::cout << "is simplicial complex:" << simplex_set.isSimplicialComplex() << std::endl;
    simplex_set.insert(proper_face0);
    simplex_set.insert(proper_face1);
    std::cout << "is simplicial complex:" << simplex_set.isSimplicialComplex() << std::endl;
    std::optional<SimplexDegree> is_pure = simplex_set.isPureSimplicialComplex();
    if (is_pure.has_value()) {
        std::cout << "is pure simplicial complex:" << is_pure.value() << std::endl;
    }
    SimplicialSurface3D surface(simplex_set);
    std::cout << "star:" << surface.star(Simplex(std::set<size_t>{0})) << std::endl;
    std::cout << "closure:" << surface.closure(Simplex(std::set<size_t>{0})) << std::endl;
    std::cout << "link:" << surface.link(Simplex(std::set<size_t>{0})) << std::endl;
    std::cout << "boundry:" << surface.boundry(simplex_set) << std::endl;
    std::cout << surface << std::endl;
}