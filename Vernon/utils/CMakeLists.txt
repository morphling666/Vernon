add_library(VernonSerialization STATIC serialization.cpp)
target_include_directories(VernonSerialization PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonSerialization PUBLIC nlohmann_json::nlohmann_json Eigen3::Eigen)

add_library(
    VernonUtils STATIC
    ${CMAKE_SOURCE_DIR}/Vernon/env.cpp
    base64.cpp
    graph.cpp
    log.cpp
    noise.cpp
    numeric.cpp
    parallel.cpp
    perlin.cpp
    sample_algorithm.cpp
    task_graph.cpp)
target_include_directories(VernonUtils PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonUtils PUBLIC VernonSerialization)
