cmake_minimum_required(VERSION 3.5)

project(physics_engine)

set(CMAKE_AUTOUIC OFF)
set(CMAKE_AUTOMOC OFF)
set(CMAKE_AUTORCC OFF)

file(GLOB BASE_SOURCE *.cpp)
file(GLOB KINEMATIC_SOURCE kinematics/*.cpp)

set(PHYSICS_SOURCE ${BASE_SOURCE} ${KINEMATIC_SOURCE} PARENT_SCOPE)

#add_library(physics_engine STATIC ${BASE_SOURCE} ${KINEMATIC_SOURCE})
# add_library(physics_engine SHARED ${BASE_SOURCE} ${KINEMATIC_SOURCE})

# if (${QT_BACKEND})
#     target_link_libraries(physics_engine PRIVATE Qt${QT_VERSION_MAJOR}::OpenGLWidgets)
# else()
#     target_link_libraries(physics_engine PRIVATE jsoncpp tinyxml2 ${OpenCV_LIBS} ${OpenGLLIB} ${CocoaLIB} ${IOKitLIB} ${CoreVideoLIB} glfw)
# endif()