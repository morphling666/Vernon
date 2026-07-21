set(VERNON_DSL_SOURCE_DIR
    "${CMAKE_SOURCE_DIR}/../VernonDSL"
    CACHE PATH "Path to the VernonDSL source tree")

if(NOT TARGET VCore)
    message(FATAL_ERROR "IncludePipeline.cmake must be included after creating VCore")
endif()
if(NOT EXISTS "${VERNON_DSL_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "VERNON_DSL_SOURCE_DIR must point to VernonDSL")
endif()

set(VERNON_ENABLE_COMPILER
    OFF
    CACHE BOOL "" FORCE)
set(VERNON_ENABLE_RUNTIME
    ON
    CACHE BOOL "" FORCE)
set(VERNON_ENABLE_CUDA_RUNTIME
    ON
    CACHE BOOL "Enable CUDA pipeline runtime")
set(VERNON_ENABLE_VULKAN_RUNTIME
    OFF
    CACHE BOOL "Enable Vulkan pipeline runtime")

add_subdirectory("${VERNON_DSL_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/VernonRuntime")
target_link_libraries(VCore PUBLIC Vernon::Runtime)

# Statically links relocatable CPU pipeline artifacts into a game target. Runtime never parses or relocates these
# objects; the generated translation unit registers their stable C ABI symbols before pipeline assets are loaded.
function(vernon_link_cpu_pipeline_assets target)
    if(NOT TARGET "${target}")
        message(FATAL_ERROR "vernon_link_cpu_pipeline_assets target does not exist: ${target}")
    endif()
    set(manifests ${ARGN})
    if(NOT manifests)
        return()
    endif()

    set(registry_source "#include <VernonRuntime.h>\n\n")
    set(registrations "")
    foreach(manifest IN LISTS manifests)
        get_filename_component(manifest "${manifest}" ABSOLUTE)
        get_filename_component(asset_dir "${manifest}" DIRECTORY)
        file(READ "${manifest}" document)
        string(
            JSON
            target_name
            ERROR_VARIABLE
            json_error
            GET
            "${document}"
            target)
        if(json_error
           OR NOT
              target_name
              STREQUAL
              "cpu")
            message(FATAL_ERROR "Invalid CPU pipeline manifest: ${manifest}")
        endif()
        string(JSON stage_count LENGTH "${document}" stage_artifacts)
        if(stage_count EQUAL 0)
            message(FATAL_ERROR "CPU pipeline has no stages: ${manifest}")
        endif()
        math(EXPR last_stage "${stage_count} - 1")
        foreach(index RANGE 0 ${last_stage})
            string(
                JSON
                stage_id
                MEMBER
                "${document}"
                stage_artifacts
                ${index})
            string(
                JSON
                format
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                format)
            if(NOT
               format
               STREQUAL
               "relocatable_object")
                continue()
            endif()
            string(
                JSON
                symbol
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                symbol)
            string(
                JSON
                triple
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                target_triple)
            string(
                JSON
                relative_object
                GET
                "${document}"
                stage_artifacts
                "${stage_id}"
                artifact
                path)
            if(CMAKE_SYSTEM_NAME STREQUAL "iOS")
                if(NOT
                   triple
                   MATCHES
                   "^arm64-apple-ios")
                    message(FATAL_ERROR "iOS pipeline object has incompatible triple: ${triple}")
                endif()
            elseif(
                WIN32
                AND NOT
                    triple
                    MATCHES
                    "windows")
                message(FATAL_ERROR "Windows pipeline object has incompatible triple: ${triple}")
            elseif(
                APPLE
                AND NOT
                    triple
                    MATCHES
                    "apple-macos")
                message(FATAL_ERROR "macOS pipeline object has incompatible triple: ${triple}")
            elseif(
                UNIX
                AND NOT APPLE
                AND NOT
                    triple
                    MATCHES
                    "linux")
                message(FATAL_ERROR "Linux pipeline object has incompatible triple: ${triple}")
            endif()
            get_filename_component(object_path "${asset_dir}/${relative_object}" ABSOLUTE)
            if(NOT EXISTS "${object_path}")
                message(FATAL_ERROR "CPU pipeline object does not exist: ${object_path}")
            endif()
            set_source_files_properties("${object_path}" PROPERTIES EXTERNAL_OBJECT TRUE GENERATED FALSE)
            target_sources("${target}" PRIVATE "${object_path}")
            string(
                APPEND
                registry_source
                "extern \"C\" VernonStatus ${symbol}("
                "const VernonCpuInvocation *);\n")
            string(LENGTH "${symbol}" symbol_size)
            string(
                APPEND
                registrations
                "    vernonRuntimeRegisterStaticCpuEntry("
                "{\"${symbol}\", ${symbol_size}}, &${symbol});\n")
        endforeach()
    endforeach()
    string(
        APPEND
        registry_source
        "\nnamespace {\nstruct VernonCpuPipelineRegistration {\n"
        "  VernonCpuPipelineRegistration() {\n"
        "${registrations}"
        "  }\n};\n"
        "VernonCpuPipelineRegistration vernonCpuPipelineRegistration;\n"
        "} // namespace\n")
    set(registry_path "${CMAKE_CURRENT_BINARY_DIR}/${target}_vernon_cpu_registry.cpp")
    file(
        GENERATE
        OUTPUT "${registry_path}"
        CONTENT "${registry_source}")
    target_sources("${target}" PRIVATE "${registry_path}")
endfunction()
