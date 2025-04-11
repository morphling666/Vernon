cmake_minimum_required(VERSION 3.11)

project(Editor VERSION 0.1 LANGUAGES CXX)

file(GLOB BASE_SOURCES editor.cpp main.cpp)
file(GLOB QUADRUPED_SOURCES quadruped/*.cpp)

add_executable(Editor ${BASE_SOURCES} ${QUADRUPED_SOURCES})

target_link_libraries(Editor PRIVATE VCore)
# target_link_libraries(Editor PUBLIC VCore nlohmann_json::nlohmann_json ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB})
