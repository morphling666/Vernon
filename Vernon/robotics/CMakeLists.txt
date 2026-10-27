cmake_minimum_required(VERSION 3.11)

project(robotics)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB CONTROLLER_SOURCE controller/*.cpp)
file(GLOB PLANNING_SOURCE planning/*.cpp)
file(GLOB TRAJ_SOURCE planning/trajectories/*.cpp)
file(GLOB LOCOMOTION_SOURCE locomotion/*.cpp)

set(ROBOTICS_SOURCE
    ${BASE_SOURCE}
    ${CONTROLLER_SOURCE}
    ${PLANNING_SOURCE}
    ${TRAJ_SOURCE}
    ${LOCOMOTION_SOURCE}
    PARENT_SCOPE)

# add_library(robotics STATIC ${BASE_SOURCE}) add_library(robotics SHARED ${BASE_SOURCE})

# if (${QT_BACKEND}) target_link_libraries(robotics PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets) else()
# target_link_libraries(robotics PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB}
# ${CoreVideoLIB} glfw) endif()
