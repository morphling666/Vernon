file(GLOB TEST_SOURCES *.cpp)

add_executable(RobotSimulatorTests ${TEST_SOURCES})
target_link_libraries(RobotSimulatorTests PRIVATE RobotSimulator GTest::gtest_main)
target_compile_definitions(RobotSimulatorTests PRIVATE VERNON_COOKED_ASSET_DIR="${VERNON_COOKED_ASSET_DIR}")

if(WIN32)
    add_custom_command(
        TARGET RobotSimulatorTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:RobotSimulatorTests>)
endif()

include(GoogleTest)
# The editor tests draw to a window's swapchain, so they carry the label `gui`; `ctest -LE gui` skips them.
gtest_discover_tests(
    RobotSimulatorTests
    TEST_FILTER
    "-EditorTest.*"
    DISCOVERY_TIMEOUT
    60)
gtest_discover_tests(
    RobotSimulatorTests
    TEST_FILTER
    "EditorTest.*"
    DISCOVERY_TIMEOUT
    60
    PROPERTIES LABELS gui)
