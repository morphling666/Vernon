cmake_minimum_required(VERSION 3.11)

project(animation)

file(GLOB BASE_SOURCE *.cpp)

add_library(animation STATIC ${BASE_SOURCE})
