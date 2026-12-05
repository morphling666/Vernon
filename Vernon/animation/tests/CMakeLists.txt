file(GLOB TEST_SOURCES *.cpp)

add_executable(AnimationUnitTests ${TEST_SOURCES})

target_link_libraries(AnimationUnitTests VernonEngine GTest::gtest_main)

if(WIN32)
    add_custom_command(
        TARGET AnimationUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:AnimationUnitTests>)
endif()

include(GoogleTest)
gtest_discover_tests(AnimationUnitTests DISCOVERY_TIMEOUT 60)
