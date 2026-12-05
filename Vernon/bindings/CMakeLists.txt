cmake_minimum_required(VERSION 3.11)

project(bindings)

file(GLOB PYTHON_SOURCE python/src/*.cpp)
file(GLOB PYTHON_BIND python/libvcore.cpp)

set(WRAPPER_SOURCE
    ${PYTHON_SOURCE}
    PARENT_SCOPE)
set(BINDING_SOURCE
    ${PYTHON_BIND}
    PARENT_SCOPE)

# target_link_libraries(wrapper PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB}
# ${CoreVideoLIB} glfw)
