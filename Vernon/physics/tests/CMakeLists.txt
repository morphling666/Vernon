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

# The batch tests' Step Programs and world files, cooked from the physics batches of programs.py. The cooker emits host
# CPU objects, which a cross build cannot link.
if(NOT CMAKE_CROSSCOMPILING)
    set(physics_programs "${CMAKE_CURRENT_BINARY_DIR}/programs")
    set(physics_python "${CMAKE_SOURCE_DIR}/frontend/python")
    file(
        GLOB
        physics_sources
        CONFIGURE_DEPENDS
        "${physics_python}/engine/physics/*.py")
    get_property(python GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON)
    get_property(cook_python_path GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON_PATH)
    set(world_python_path "${physics_python}" ${cook_python_path})
    if(CMAKE_HOST_WIN32)
        list(
            JOIN
            world_python_path
            "$<SEMICOLON>"
            world_python_path)
    else()
        list(
            JOIN
            world_python_path
            ":"
            world_python_path)
    endif()
    set(worlds)
    foreach(
        batch IN
        ITEMS pendulum
              limited_pendulum
              ball
              soft_ball
              bouncy_ball
              littledog_stand)
        vernon_add_program_asset(
            PhysicsTestBatch_${batch}
            SOURCE
            "${physics_python}/engine/physics/programs.py:${batch}"
            TARGET
            cpu
            OUTPUT_DIRECTORY
            "${physics_programs}/physics/tests/${batch}"
            PYTHON_PATH
            "${physics_python}"
            DEPENDS
            ${physics_sources})
        target_link_libraries(PhysicsUnitTests PRIVATE PhysicsTestBatch_${batch})
        set(world "${physics_programs}/worlds/${batch}.world.json")
        add_custom_command(
            OUTPUT "${world}" "${physics_programs}/worlds/${batch}.world.bin"
            COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=${world_python_path}" "${python}" -m engine.physics.programs
                    ${batch} -o "${physics_programs}/worlds"
            DEPENDS ${physics_sources}
            COMMENT "Writing the physics world ${batch}"
            VERBATIM)
        list(APPEND worlds "${world}")
    endforeach()
    add_custom_target(PhysicsTestWorlds DEPENDS ${worlds})
    add_dependencies(PhysicsUnitTests PhysicsTestWorlds)
    target_compile_definitions(PhysicsUnitTests PRIVATE VERNON_PHYSICS_TEST_PROGRAMS="${physics_programs}")
    # The physics System's tiers and builtin deformables, which VCore cooks and links.
    add_dependencies(PhysicsUnitTests VernonPhysicsWorlds)
    target_compile_definitions(PhysicsUnitTests PRIVATE VERNON_PHYSICS_COOKED_ASSETS="${VERNON_COOKED_ASSET_DIR}")
endif()

# Add the tests to the CTest suite
include(GoogleTest)
gtest_discover_tests(PhysicsUnitTests)
