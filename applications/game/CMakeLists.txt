cmake_minimum_required(VERSION 3.11)

project(game VERSION 0.1 LANGUAGES CXX)

file(GLOB BASE_SOURCES hero.cpp player.cpp)
file(GLOB CLIENT_SOURCES client/main.cpp client/client.cpp client/client_proxy.cpp)

add_executable(Game ${BASE_SOURCES} ${CLIENT_SOURCES})
#target_link_libraries(Game PUBLIC Vernon ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
target_link_libraries(Game PUBLIC Vernon)