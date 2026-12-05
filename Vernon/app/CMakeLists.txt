add_library(
    VernonApp STATIC
    asset_bootstrap.cpp
    ui/application.cpp
    ui/device_input.cpp
    ui/gui.cpp
    ui/ui.cpp
    ui/ui_renderer.cpp
    ui/window.cpp)
target_include_directories(VernonApp PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonApp
    PUBLIC VernonImGui
           VernonModel
           VernonPhysics
           VernonRender
           SDL3::SDL3)
target_compile_definitions(VernonApp PRIVATE VERNON_COOKED_ASSET_DIR="${VERNON_COOKED_ASSET_DIR}/")
