file(GLOB TEST_SOURCES *.cpp)

add_executable(AssetUnitTests ${TEST_SOURCES})
target_link_libraries(AssetUnitTests VernonAsset GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(AssetUnitTests DISCOVERY_TIMEOUT 60)
