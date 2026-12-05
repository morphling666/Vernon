file(GLOB TEST_SOURCES *.cpp)

add_executable(PcgUnitTests ${TEST_SOURCES})

target_link_libraries(PcgUnitTests VernonEngine GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(PcgUnitTests DISCOVERY_TIMEOUT 60)
