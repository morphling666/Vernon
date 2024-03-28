cmake_minimum_required(VERSION 3.11)

project(game VERSION 0.1 LANGUAGES CXX)

file(GLOB BASE_SOURCES *.cpp)
file(GLOB CLIENT_SOURCES client/*.cpp)

add_executable(Game ${BASE_SOURCES} ${CLIENT_SOURCES})
#target_link_libraries(Game PUBLIC Vernon ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
target_link_libraries(Game PUBLIC Vernon)