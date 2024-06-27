cmake_minimum_required(VERSION 3.11)

project(CacheModel VERSION 0.1 LANGUAGES CXX)

file(GLOB BASE_SOURCES cache_model.cpp main.cpp)

add_executable(CacheModel ${BASE_SOURCES})
target_link_libraries(CacheModel PUBLIC VCore)
# target_link_libraries(robot_simulator PUBLIC VCore ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)