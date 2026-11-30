# The mesh and its operator framework without the algorithms, so CPU-only libraries such as render's tables can hold
# meshes without linking the engine.
add_library(
    VernonSurfaceMesh STATIC
    surface_mesh/mesh_attributes.cpp
    surface_mesh/mesh_change.cpp
    surface_mesh/mesh_operator.cpp
    surface_mesh/polygon_triangulation.cpp
    surface_mesh/shapes.cpp
    surface_mesh/surface_mesh.cpp)
target_include_directories(VernonSurfaceMesh PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonSurfaceMesh
    PUBLIC VernonUtils
    PRIVATE CDT::CDT)

add_library(
    VernonGeometry STATIC
    algorithm/bijective_parameterization.cpp
    algorithm/compute_normals.cpp
    algorithm/convex_decompose.cpp
    algorithm/generate_tangents.cpp
    algorithm/heat_geodesic.cpp
    algorithm/marching_cubes.cpp
    algorithm/quadric_error_metric.cpp
    algorithm/quick_hull.cpp
    algorithm/simulation_generators.cpp
    algorithm/tetrahedralize.cpp
    algorithm/unwrap_uvs.cpp
    algorithm/weld.cpp
    common/octree.cpp
    common/sdf_shape.cpp
    common/sparse_sdf.cpp
    ddg/operator.cpp
    volume_mesh/tet_mesh.cpp)
target_include_directories(
    VernonGeometry
    PUBLIC ${CMAKE_SOURCE_DIR}/Vernon
    PRIVATE ${CMAKE_SOURCE_DIR}/Vernon/external/v-hacd/include)
target_link_libraries(
    VernonGeometry
    PUBLIC VernonSurfaceMesh VernonUtils
    PRIVATE CDT::CDT)
