cmake_minimum_required(VERSION 3.5)

project(arch)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB ECS_SOURCE ecs/*.cpp)
file(GLOB UISYS_SOURCE ui_system/*.cpp)

set(ARCH_SOURCE ${ECS_SOURCE} ${UISYS_SOURCE} PARENT_SCOPE)

#add_library(arch STATIC ${ECS_SOURCE} ${UISYS_SOURCE})
# add_library(arch SHARED ${ECS_SOURCE} ${UISYS_SOURCE})
# target_link_libraries(arch PUBLIC jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
