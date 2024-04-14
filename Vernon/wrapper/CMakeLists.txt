cmake_minimum_required(VERSION 3.5)

project(wrapper)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB RUST_SOURCE rust/*.cpp)
set(WRAPPER_SOURCE ${RUST_SOURCE} PARENT_SCOPE)
#add_library(wrapper STATIC ${RUST_SOURCE})
# add_library(wrapper SHARED ${RUST_SOURCE})
# target_link_libraries(wrapper PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)