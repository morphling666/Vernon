cmake_minimum_required(VERSION 3.11)

project(render)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB ASSET_SOURCE asset/*.cpp)
file(GLOB SHADER_ASSET_SOURCE asset/shader/*.cpp)
file(GLOB TEXTURE_ASSET_SOURCE asset/texture/*.cpp)
file(GLOB LIGHT_SOURCE light/*.cpp)
file(GLOB MATERIAL_SOURCE material/*.cpp)
file(GLOB PASS_SOURCE pass/*.cpp)
file(GLOB OPENGL_SOURCE ../backends/OpenGL/*.cpp)

set(RENDER_SOURCE
    ${BASE_SOURCE}
    ${ASSET_SOURCE}
    ${SHADER_ASSET_SOURCE}
    ${TEXTURE_ASSET_SOURCE}
    ${LIGHT_SOURCE}
    ${MATERIAL_SOURCE}
    ${PASS_SOURCE}
    ${OPENGL_SOURCE}
    PARENT_SCOPE)
# add_library(render STATIC ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE}) add_library(render SHARED ${BASE_SOURCE}
# ${LIGHT_SOURCE} ${MATERIAL_SOURCE})

# if (${QT_BACKEND}) target_link_libraries(render PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets) else()
# target_link_libraries(render PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB}
# ${CoreVideoLIB} glfw) endif()
