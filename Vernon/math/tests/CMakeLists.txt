# tests/CMakeLists.txt
file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(MathUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(MathUnitTests VernonEngine GTest::gtest_main)

if(WIN32)
    add_custom_command(
        TARGET MathUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:MathUnitTests>)
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(MathUnitTests DISCOVERY_TIMEOUT 60)
