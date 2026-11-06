add_library(
    VernonProgramCore STATIC
    core/program_asset.cpp
    core/program_binding.cpp
    core/program_binding_validation.cpp
    core/program_graph.cpp
    core/program_invocation.cpp
    core/program_provider.cpp
    core/program_recording.cpp
    core/program_resource_binding.cpp
    core/program_runtime.cpp
    core/program_schedule.cpp)

target_include_directories(VernonProgramCore PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)

target_link_libraries(VernonProgramCore PUBLIC VernonAsset Vernon::Runtime)

set(PROGRAM_SOURCE PARENT_SCOPE)
