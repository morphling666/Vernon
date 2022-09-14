cmake_minimum_required(VERSION 3.5)

project(animation)

# include_directories(..)

file(GLOB BASE_SOURCE *.cpp)

add_library(animation STATIC ${BASE_SOURCE})
