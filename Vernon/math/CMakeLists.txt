cmake_minimum_required(VERSION 3.11)

project(math)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB OPTIMIZATION_SOURCE optimization/*.cpp)
file(GLOB SOLVERS_SOURCE solvers/*.cpp)
file(GLOB SYMBOLIC_SOURCE symbolic/*.cpp)

set(MATH_SOURCE
    ${BASE_SOURCE}
    ${OPTIMIZATION_SOURCE}
    ${SOLVERS_SOURCE}
    ${SYMBOLIC_SOURCE}
    PARENT_SCOPE)
