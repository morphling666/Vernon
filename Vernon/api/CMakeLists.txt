add_library(
    VernonApi STATIC
    api_runtime.cpp
    generated/vernon_api_thunks.cpp
    impl/viewport_impl.cpp
    impl/world_impl.cpp
    transform_abi.cpp)
target_include_directories(VernonApi PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonApi PUBLIC VernonEngine)

# Rewrites the generated files from the schema; the ApiGeneratedUpToDate test fails while they differ.
add_custom_target(
    vernon_api_generate
    COMMAND ${Python_EXECUTABLE} -m engine.api_gen
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    VERBATIM)
