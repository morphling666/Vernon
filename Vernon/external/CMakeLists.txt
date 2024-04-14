cmake_minimum_required(VERSION 3.5)

project(external)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB IMGUI_SOURCE imgui/backends/imgui_impl_glfw.cpp imgui/backends/imgui_impl_opengl3.cpp
    imgui/imgui.cpp imgui/imgui_demo.cpp imgui/imgui_draw.cpp imgui/imgui_tables.cpp imgui/imgui_widgets.cpp)

set(EXTERNAL_SOURCE ${IMGUI_SOURCE} PARENT_SCOPE)

#add_library(external STATIC ${IMGUI_SOURCE})
# add_library(external SHARED ${IMGUI_SOURCE})
# target_link_libraries(external PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
