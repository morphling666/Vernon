cmake_minimum_required(VERSION 3.11)

project(vernon_editor VERSION 0.1 LANGUAGES CXX)

file(GLOB V_SOURCES main.cpp editor.cpp)

add_executable(vernon_editor ${V_SOURCES})
#target_link_libraries(Game PUBLIC Vernon ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
target_link_libraries(vernon_editor PUBLIC Vernon)