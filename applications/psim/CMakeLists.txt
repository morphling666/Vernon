# Example usage:
#  mkdir build
#  cd build
#  cmake -g "Visual Studio 14 2015" ..

cmake_minimum_required(VERSION 3.11)
project(vulkan_test C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Libraries
find_package(Vulkan REQUIRED)
#find_library(VULKAN_LIBRARY
  #NAMES vulkan vulkan-1)
#set(LIBRARIES "glfw;${VULKAN_LIBRARY}")
set(LIBRARIES "glfw;Vulkan::Vulkan")

# Use vulkan headers from glfw:
# include_directories(${GLFW_DIR}/deps)
link_directories(/usr/local/lib)

file(GLOB BASE_SOURCES main.cpp)

add_executable(vulkan_test ${BASE_SOURCES})
target_link_libraries(vulkan_test ${LIBRARIES})
