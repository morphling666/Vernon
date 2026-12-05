add_library(
    VernonPhysics STATIC
    articulation.cpp
    batch_physics.cpp
    continuum_pools.cpp
    deformable_colliders.cpp
    deformable_derivation.cpp
    deformable_pools.cpp
    ground_patch.cpp
    kinematics/jacobian_ik.cpp
    kinematics/joint_param.cpp
    kinematics/kinematic_graph.cpp
    kinematics/link_tree.cpp
    motor.cpp
    multibody.cpp
    physics_assets.cpp
    physics_system.cpp
    physics_traits.cpp
    pool_tables.cpp
    tree_rows.cpp)
target_include_directories(VernonPhysics PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonPhysics
    PUBLIC VernonGeometry
           VernonMath
           VernonProgramCore
           VernonWorld
           nlohmann_json::nlohmann_json)
target_compile_definitions(VernonPhysics PRIVATE VERNON_COOKED_ASSET_DIR="${VERNON_COOKED_ASSET_DIR}/")
