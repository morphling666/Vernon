cmake_minimum_required(VERSION 3.11)

project(robot_simulator VERSION 0.1 LANGUAGES CXX)

file(GLOB BASE_SOURCES editor.cpp main.cpp)

add_executable(robot_simulator ${BASE_SOURCES})
target_link_libraries(robot_simulator PRIVATE Vernon ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
