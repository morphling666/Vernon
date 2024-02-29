cmake_minimum_required(VERSION 3.5)

project(binding)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB RUST_SOURCE rust/*.cpp)

add_library(binding STATIC ${RUST_SOURCE})
#add_library(external SHARED ${ECS_SOURCE} ${UISYS_SOURCE})