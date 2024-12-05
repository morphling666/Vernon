cmake_minimum_required(VERSION 3.11)

project(Editor VERSION 0.1 LANGUAGES CXX)

file(GLOB BASE_SOURCES editor.cpp main.cpp)

add_executable(Editor ${BASE_SOURCES})
target_link_libraries(Editor PUBLIC VCore ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB})

# target_link_libraries(robot_simulator PUBLIC VCore ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
