file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(PhysicsUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(PhysicsUnitTests VernonEngine GTest::gtest_main)

if(WIN32)
    add_custom_command(
        TARGET PhysicsUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:PhysicsUnitTests>)
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(PhysicsUnitTests)
