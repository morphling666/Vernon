add_library(
    VernonImGui STATIC
    imgui/backends/imgui_impl_sdl3.cpp
    imgui/imgui.cpp
    imgui/imgui_demo.cpp
    imgui/imgui_draw.cpp
    imgui/imgui_tables.cpp
    imgui/imgui_widgets.cpp
    ImGuizmo/src/ImGuizmo.cpp)
target_include_directories(VernonImGui PUBLIC imgui imgui/backends ImGuizmo/src)
# Every translation unit that includes imgui.h must see the same configuration, so it is a usage requirement.
target_compile_definitions(VernonImGui PUBLIC IMGUI_USER_CONFIG="${CMAKE_SOURCE_DIR}/Vernon/app/ui/imgui_config.h")
target_link_libraries(VernonImGui PUBLIC SDL3::SDL3)
