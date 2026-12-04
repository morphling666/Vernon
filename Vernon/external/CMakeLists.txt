add_library(
    VernonImGui STATIC
    "${imgui_SOURCE_DIR}/backends/imgui_impl_sdl3.cpp"
    "${imgui_SOURCE_DIR}/imgui.cpp"
    "${imgui_SOURCE_DIR}/imgui_demo.cpp"
    "${imgui_SOURCE_DIR}/imgui_draw.cpp"
    "${imgui_SOURCE_DIR}/imgui_tables.cpp"
    "${imgui_SOURCE_DIR}/imgui_widgets.cpp"
    "${ImGuizmo_SOURCE_DIR}/src/ImGuizmo.cpp")
target_include_directories(VernonImGui PUBLIC "${imgui_SOURCE_DIR}" "${imgui_SOURCE_DIR}/backends"
                                              "${ImGuizmo_SOURCE_DIR}/src")
# Every translation unit that includes imgui.h must see the same configuration, so it is a usage requirement.
target_compile_definitions(VernonImGui PUBLIC IMGUI_USER_CONFIG="${CMAKE_SOURCE_DIR}/Vernon/app/ui/imgui_config.h"
                                              VERNON_IMGUI_FONT_PATH="${imgui_SOURCE_DIR}/misc/fonts/DroidSans.ttf")
target_link_libraries(VernonImGui PUBLIC SDL3::SDL3)
