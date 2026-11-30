add_library(VernonAnimation STATIC animation.cpp skeleton.cpp skin_animation_system.cpp)
target_include_directories(VernonAnimation PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonAnimation PUBLIC VernonPhysics VernonWorld)
