cmake_minimum_required(VERSION 3.5)

project(render)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB LIGHT_SOURCE light/*.cpp)
file(GLOB MATERIAL_SOURCE material/*.cpp)
file(GLOB PASS_SOURCE pass/*.cpp)

set(RENDER_SOURCE ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE} ${PASS_SOURCE} PARENT_SCOPE)
#add_library(render STATIC ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE})
# add_library(render SHARED ${BASE_SOURCE} ${LIGHT_SOURCE} ${MATERIAL_SOURCE})

# if (${QT_BACKEND})
#     target_link_libraries(render PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets)
# else()
#     target_link_libraries(render PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
# endif()