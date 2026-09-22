cmake_minimum_required(VERSION 3.11)

project(geometry)

file(GLOB BASE_SOURCE *.cpp)
list(REMOVE_ITEM BASE_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/curve.cpp")
file(GLOB ALGORITHM_SOURCE algorithm/*.cpp)
file(GLOB COMMON_SOURCE common/*.cpp)
file(GLOB MESH_SOURCE volume_mesh/*.cpp)
file(GLOB SURFACE_MESH_SOURCE surface_mesh/*.cpp)
file(GLOB VORONOI_SOURCE voronoi/*.cpp)
list(
    REMOVE_ITEM
    VORONOI_SOURCE
    "${CMAKE_CURRENT_SOURCE_DIR}/voronoi/delaunay3D.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/voronoi/voronoi.cpp")

set(GEOMETRY_SOURCE
    ${BASE_SOURCE}
    ${ALGORITHM_SOURCE}
    ${COMMON_SOURCE}
    ${MESH_SOURCE}
    ${SURFACE_MESH_SOURCE}
    ${VORONOI_SOURCE}
    PARENT_SCOPE)

# add_library(geometry STATIC ${BASE_SOURCE} ${ALGORITHM_SOURCE} ${COMMON_SOURCE} ${MESH_SOURCE} ${VORONOI_SOURCE})
# add_library(geometry SHARED ${BASE_SOURCE} ${ALGORITHM_SOURCE} ${COMMON_SOURCE} ${MESH_SOURCE} ${VORONOI_SOURCE})

# if (${QT_BACKEND}) target_link_libraries(geometry PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets) else()
# target_link_libraries(geometry PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB}
# ${CoreVideoLIB} glfw) endif()
