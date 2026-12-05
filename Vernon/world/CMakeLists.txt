cmake_minimum_required(VERSION 3.11)

project(world)

add_library(VernonWorld STATIC schedule.cpp transform_hierarchy.cpp world.cpp)
target_include_directories(VernonWorld PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonWorld PUBLIC VernonUtils)
