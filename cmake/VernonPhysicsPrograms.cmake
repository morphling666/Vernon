# The physics world's step Programs (frontend/python/engine/physics/world_step.py), one per capacity tier: f64 for the
# CPU and f32 for each enabled GPU backend, each beside its world file under builtin/physics/world, which the physics
# System binds it with.
set(VERNON_PHYSICS_WORLD_TIERS
    16
    32
    128
    256
    1024
    CACHE STRING "Body capacities of the physics world's step tiers, as world_step.py declares them")

set(_physics_python "${CMAKE_SOURCE_DIR}/frontend/python")
file(
    GLOB
    _physics_sources
    CONFIGURE_DEPENDS
    "${_physics_python}/engine/physics/*.py")
get_property(_physics_cook_python GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON)
get_property(_physics_cook_path GLOBAL PROPERTY VERNON_PROGRAM_COOK_PYTHON_PATH)
set(_physics_world_path "${_physics_python}" ${_physics_cook_path})
if(CMAKE_HOST_WIN32)
    list(
        JOIN
        _physics_world_path
        "$<SEMICOLON>"
        _physics_world_path)
else()
    list(
        JOIN
        _physics_world_path
        ":"
        _physics_world_path)
endif()

set(_physics_world_files)
foreach(_tier IN LISTS VERNON_PHYSICS_WORLD_TIERS)
    set(_variants "tier${_tier}_f64|cpu|builtin")
    if(VERNON_ENABLE_VULKAN_RUNTIME)
        list(APPEND _variants "tier${_tier}_f32|vulkan|vulkan/builtin")
    endif()
    if(VERNON_ENABLE_DIRECTX12_RUNTIME)
        list(APPEND _variants "tier${_tier}_f32|directx|directx/builtin")
    endif()
    if(VERNON_ENABLE_METAL_RUNTIME)
        list(APPEND _variants "tier${_tier}_f32|metal|metal/builtin")
    endif()
    foreach(_variant IN LISTS _variants)
        string(
            REPLACE "|"
                    ";"
                    _parts
                    "${_variant}")
        list(
            GET
            _parts
            0
            _asset)
        list(
            GET
            _parts
            1
            _target)
        list(
            GET
            _parts
            2
            _root)
        vernon_add_program_asset(
            VernonPhysicsWorld_${_asset}_${_target}
            SOURCE
            "${_physics_python}/engine/physics/world_step.py:${_asset}"
            TARGET
            ${_target}
            OUTPUT_DIRECTORY
            "${VERNON_COOKED_ASSET_DIR}/${_root}/physics/world/${_asset}"
            PYTHON_PATH
            "${_physics_python}"
            DEPENDS
            ${_physics_sources})
        target_link_libraries(VCore PRIVATE VernonPhysicsWorld_${_asset}_${_target})
    endforeach()
    foreach(_asset IN ITEMS tier${_tier}_f64 tier${_tier}_f32)
        set(_world "${VERNON_COOKED_ASSET_DIR}/builtin/physics/world/${_asset}.world.json")
        add_custom_command(
            OUTPUT "${_world}" "${VERNON_COOKED_ASSET_DIR}/builtin/physics/world/${_asset}.world.bin"
            COMMAND "${CMAKE_COMMAND}" -E env "PYTHONPATH=${_physics_world_path}" "${_physics_cook_python}" -m
                    engine.physics.world_step ${_asset} -o "${VERNON_COOKED_ASSET_DIR}/builtin/physics/world"
            DEPENDS ${_physics_sources}
            COMMENT "Writing the physics world ${_asset}"
            VERBATIM)
        list(APPEND _physics_world_files "${_world}")
    endforeach()
endforeach()
# The authored deformables (assets/builtin/physics/deformables/*.deformable.json, deformable_assets.py): per manifest
# its substep Program, f64 for the CPU and f32 for each enabled GPU backend, and its world files beside the tiers' under
# builtin/physics/deformables.
file(
    GLOB
    _deformable_manifests
    CONFIGURE_DEPENDS
    "${CMAKE_SOURCE_DIR}/assets/builtin/physics/deformables/*.deformable.json")
foreach(_manifest IN LISTS _deformable_manifests)
    get_filename_component(_file "${_manifest}" NAME)
    string(
        REPLACE ".deformable.json"
                ""
                _deformable
                "${_file}")
    set(_variants "${_deformable}_f64|cpu|builtin")
    if(VERNON_ENABLE_VULKAN_RUNTIME)
        list(APPEND _variants "${_deformable}_f32|vulkan|vulkan/builtin")
    endif()
    if(VERNON_ENABLE_DIRECTX12_RUNTIME)
        list(APPEND _variants "${_deformable}_f32|directx|directx/builtin")
    endif()
    if(VERNON_ENABLE_METAL_RUNTIME)
        list(APPEND _variants "${_deformable}_f32|metal|metal/builtin")
    endif()
    foreach(_variant IN LISTS _variants)
        string(
            REPLACE "|"
                    ";"
                    _parts
                    "${_variant}")
        list(
            GET
            _parts
            0
            _asset)
        list(
            GET
            _parts
            1
            _target)
        list(
            GET
            _parts
            2
            _root)
        vernon_add_program_asset(
            VernonPhysicsDeformable_${_asset}_${_target}
            SOURCE
            "${_physics_python}/engine/physics/deformable_assets.py:${_asset}"
            TARGET
            ${_target}
            OUTPUT_DIRECTORY
            "${VERNON_COOKED_ASSET_DIR}/${_root}/physics/deformables/${_asset}"
            PYTHON_PATH
            "${_physics_python}"
            DEPENDS
            ${_physics_sources}
            ${_deformable_manifests})
        target_link_libraries(VCore PRIVATE VernonPhysicsDeformable_${_asset}_${_target})
    endforeach()
    foreach(_asset IN ITEMS ${_deformable}_f64 ${_deformable}_f32)
        set(_world "${VERNON_COOKED_ASSET_DIR}/builtin/physics/deformables/${_asset}.world.json")
        add_custom_command(
            OUTPUT "${_world}" "${VERNON_COOKED_ASSET_DIR}/builtin/physics/deformables/${_asset}.world.bin"
            COMMAND
                "${CMAKE_COMMAND}" -E env "PYTHONPATH=${_physics_world_path}" "${_physics_cook_python}" -m
                engine.physics.deformable_assets ${_asset} -o "${VERNON_COOKED_ASSET_DIR}/builtin/physics/deformables"
            DEPENDS ${_physics_sources} ${_deformable_manifests}
            COMMENT "Writing the physics deformable ${_asset}"
            VERBATIM)
        list(APPEND _physics_world_files "${_world}")
    endforeach()
endforeach()
add_custom_target(VernonPhysicsWorlds DEPENDS ${_physics_world_files})
add_dependencies(VCore VernonPhysicsWorlds)
