file(GLOB TEST_SOURCES *.cpp)

add_executable(ApiUnitTests ${TEST_SOURCES})
target_link_libraries(ApiUnitTests PRIVATE VernonApi GTest::gtest)

if(WIN32)
    add_custom_command(
        TARGET ApiUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:ApiUnitTests>)
endif()

vernon_add_gpu_tests(ApiUnitTests FILTER_opengl33 "ApiViewportTest.*")

add_test(
    NAME ApiGeneratedUpToDate
    COMMAND ${CMAKE_COMMAND} -E env ${VERNON_API_GENERATOR_ENVIRONMENT} ${Python_EXECUTABLE} -m vernon_dsl.bindgen check
            ${VERNON_API_BINDGEN_ARGUMENTS}
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
