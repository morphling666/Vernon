# tests/CMakeLists.txt
file(GLOB TEST_SOURCES nlopt_solver_test.cpp)

# Create an executable for the tests
add_executable(MathUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
# target_link_libraries(MathUnitTests VCore NLopt::nlopt GTest::gtest_main)
target_link_libraries(MathUnitTests VCore NLopt::nlopt GTest::gtest_main)

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(MathUnitTests)