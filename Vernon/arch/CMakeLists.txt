cmake_minimum_required(VERSION 3.5)

project(arch)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB ECS_SOURCE ecs/*.cpp)
file(GLOB UISYS_SOURCE ui_system/*.cpp)

add_library(arch STATIC ${ECS_SOURCE} ${UISYS_SOURCE})
#add_library(external SHARED ${ECS_SOURCE} ${UISYS_SOURCE})
