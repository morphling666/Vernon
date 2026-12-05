add_executable(NetworkUnitTests http_client_test.cpp)

target_link_libraries(NetworkUnitTests PRIVATE VernonNetwork GTest::gtest_main)
if(WIN32)
    target_link_libraries(NetworkUnitTests PRIVATE ws2_32)
endif()

include(GoogleTest)
gtest_discover_tests(NetworkUnitTests DISCOVERY_TIMEOUT 60)
