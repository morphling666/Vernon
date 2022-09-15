cmake_minimum_required(VERSION 3.5)

project(animation)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB BASE_SOURCE *.cpp)

add_library(animation STATIC ${BASE_SOURCE})
