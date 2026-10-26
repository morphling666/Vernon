cmake_minimum_required(VERSION 3.11)

project(
    Editor
    VERSION 0.1
    LANGUAGES CXX)

file(GLOB QUADRUPED_SOURCES quadruped/*.cpp)

# The editor's systems and view, which the tests build an editor of.
add_library(RobotSimulator STATIC ${QUADRUPED_SOURCES} editor.cpp)
target_include_directories(RobotSimulator PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(RobotSimulator PUBLIC VernonApi)

add_executable(Editor main.cpp)
target_link_libraries(Editor PRIVATE RobotSimulator)

if(WIN32)
    add_custom_command(
        TARGET Editor
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:Editor>)
endif()
