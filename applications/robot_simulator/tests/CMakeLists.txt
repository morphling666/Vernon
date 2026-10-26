file(GLOB TEST_SOURCES *.cpp)

add_executable(RobotSimulatorTests ${TEST_SOURCES})
target_link_libraries(RobotSimulatorTests PRIVATE RobotSimulator GTest::gtest_main)

if(WIN32)
    add_custom_command(
        TARGET RobotSimulatorTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:RobotSimulatorTests>)
endif()

include(GoogleTest)
gtest_discover_tests(RobotSimulatorTests)
