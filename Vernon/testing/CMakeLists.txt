add_library(VernonGpuTestMain STATIC gpu_test_main.cpp test_device.cpp)
target_include_directories(VernonGpuTestMain PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonGpuTestMain PUBLIC VernonBackendGraphics GTest::gtest)
