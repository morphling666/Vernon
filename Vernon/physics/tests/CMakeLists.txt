file(GLOB TEST_SOURCES *.cpp)

# Create an executable for the tests
add_executable(PhysicsUnitTests ${TEST_SOURCES})

# Link the test executable against GoogleTest and your target library (utils in this case)
target_link_libraries(PhysicsUnitTests PRIVATE VernonEngine GTest::gtest_main)

if(WIN32)
    add_custom_command(
        TARGET PhysicsUnitTests
        POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:osqp> $<TARGET_FILE_DIR:PhysicsUnitTests>)
endif()

# The physics System's tiers and builtin deformables and continua, which VernonEngine cooks and links. The cooker emits
# host CPU objects, which a cross build cannot link.
if(NOT CMAKE_CROSSCOMPILING)
    add_dependencies(PhysicsUnitTests VernonPhysicsWorlds)
    target_compile_definitions(PhysicsUnitTests PRIVATE VERNON_PHYSICS_COOKED_ASSETS="${VERNON_COOKED_ASSET_DIR}")
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(PhysicsUnitTests DISCOVERY_TIMEOUT 60)
