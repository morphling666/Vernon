file(GLOB TEST_SOURCES *.cpp)

add_executable(ProcedualGeneratorUnitTests ${TEST_SOURCES})

target_link_libraries(ProcedualGeneratorUnitTests VernonEngine GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(ProcedualGeneratorUnitTests)
