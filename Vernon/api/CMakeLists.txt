add_library(
    VernonApi STATIC
    access.cpp
    animator.cpp
    c_values.cpp
    components.cpp
    generated/vernon_engine_api_thunks.cpp
    host_app.cpp
    host_system.cpp
    impl/animator_impl.cpp
    impl/app_impl.cpp
    impl/effects_impl.cpp
    impl/scene_impl.cpp
    impl/terrain_impl.cpp
    impl/viewport_impl.cpp
    impl/world_impl.cpp
    prefab_instance.cpp
    scene_batch.cpp
    scene_file.cpp)
target_include_directories(VernonApi PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
# The C API's variable-size results are VernonDSL's owned results (VhList, VhAllocator from vernon_host/reflect.h), so
# Host code receives them as it receives any extern's; the thunks are vernon_dsl.bindgen's, over
# vernon_host/bindgen.hpp.
target_link_libraries(VernonApi PUBLIC VernonEngine nlohmann_json::nlohmann_json Vernon::HostHeaders)

# The schema is a VernonDSL Host module, so bindgen reads it with the VernonDSL the build uses, as the program cooker
# does: a local checkout's Python sources when VERNON_DSL_SOURCE_DIR names one.
if(VERNON_DSL_SOURCE_DIR)
    set(VERNON_API_GENERATOR_ENVIRONMENT "PYTHONPATH=${VERNON_DSL_SOURCE_DIR}/python")
else()
    set(VERNON_API_GENERATOR_ENVIRONMENT "--unset=PYTHONPATH")
endif()
set(VERNON_API_GENERATOR_ENVIRONMENT
    "${VERNON_API_GENERATOR_ENVIRONMENT}"
    PARENT_SCOPE)
# The stub goes beside engine/api.py, which re-exports libvcore.api, so editors see the API's types.
set(VERNON_API_BINDGEN_ARGUMENTS
    Vernon/api/schema/vernon.py
    --output-dir
    Vernon/api/generated
    --pyi
    frontend/python/engine/api.pyi)
set(VERNON_API_BINDGEN_ARGUMENTS
    "${VERNON_API_BINDGEN_ARGUMENTS}"
    PARENT_SCOPE)

# Rewrites the generated files from the schema; the ApiGeneratedUpToDate test fails while they differ.
add_custom_target(
    vernon_api_generate
    COMMAND ${CMAKE_COMMAND} -E env ${VERNON_API_GENERATOR_ENVIRONMENT} ${Python_EXECUTABLE} -m vernon_dsl.bindgen
            generate ${VERNON_API_BINDGEN_ARGUMENTS}
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    VERBATIM)
