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

# The Host app engine/tests/test_host_app.py runs in Python mode, its main built as an executable without Python; that
# test runs the executable too and compares the scenes the two save.
set(VERNON_HOST_PROGRAMS "${CMAKE_SOURCE_DIR}/frontend/python/engine/tests/host_programs")
vernon_add_host_app(
    HostPatrolApp
    SOURCE
    "${VERNON_HOST_PROGRAMS}/patrol_asset.py:asset"
    ID
    vernon-tests/patrol
    DEPENDS
    "${VERNON_HOST_PROGRAMS}/patrol.py")
add_test(NAME HostPatrolAppRuns COMMAND HostPatrolApp --frames 8 --step 0.25 --speed 2.5 --save
                                        "${CMAKE_CURRENT_BINARY_DIR}/patrol.scene.json")

add_test(
    NAME ApiGeneratedUpToDate
    COMMAND ${CMAKE_COMMAND} -E env ${VERNON_API_GENERATOR_ENVIRONMENT} ${Python_EXECUTABLE} -m vernon_dsl.bindgen check
            ${VERNON_API_BINDGEN_ARGUMENTS}
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
