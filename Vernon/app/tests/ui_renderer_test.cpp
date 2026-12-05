#include "testing/common.h"

#include "imgui.h"

#include <SDL3/SDL.h>

#include <array>
#include <cstdint>

namespace vernon {
namespace {

constexpr float floating_offset = 32.0F;
constexpr ImVec2 floating_size{160.0F, 120.0F};

/// A red ImGui window over the main window that ImGui must still give its own platform window.
class FloatingWindow : public world::System<FloatingWindow, world::Reads<>> {
public:
    static constexpr world::Phase phase = world::Phase::Present;

    explicit FloatingWindow(world::World &) {}

    Result<Unit, std::string> run(const Context &, const world::Clock &) {
        const ImGuiViewport *main = ImGui::GetMainViewport();
        ImGuiWindowClass window_class;
        window_class.ViewportFlagsOverrideSet = ImGuiViewportFlags_NoAutoMerge;
        ImGui::SetNextWindowClass(&window_class);
        ImGui::SetNextWindowPos({main->Pos.x + floating_offset, main->Pos.y + floating_offset});
        ImGui::SetNextWindowSize(floating_size);
        ImGui::Begin("Floating", nullptr, ImGuiWindowFlags_NoDecoration);
        const ImVec2 origin = ImGui::GetWindowPos();
        ImGui::GetWindowDrawList()->AddRectFilled(origin, {origin.x + floating_size.x, origin.y + floating_size.y},
                                                  IM_COL32(255, 0, 0, 255));
        viewport_ = ImGui::GetWindowViewport()->ID;
        ImGui::End();
        return Ok(unit);
    }

    ImGuiID viewport() const { return viewport_; }

private:
    ImGuiID viewport_{};
};

std::array<int, 2> pixelSize(SDL_Window *window) {
    std::array<int, 2> size{};
    EXPECT_TRUE(SDL_GetWindowSizeInPixels(window, &size[0], &size[1])) << SDL_GetError();
    return size;
}

class UiRendererTest : public AppTestEnvironment {
protected:
    UiRendererTest() : AppTestEnvironment(GUIConfig{"TestApp", 1024, 768}) {}
    world::World world_;
};

TEST_F(UiRendererTest, SecondaryViewportPresentsItsOwnImage) {
    const FloatingWindow &floating = test_app.schedule().add<FloatingWindow>(world_).unwrap().get();
    runAndCapture(test_app, 2);
    ASSERT_EQ(ImGui::GetPlatformIO().Viewports.Size, 2);
    const ImGuiViewport *viewport = ImGui::FindViewportByID(floating.viewport());
    ASSERT_NE(viewport, ImGui::GetMainViewport());
    ASSERT_NE(viewport->RendererUserData, nullptr);

    const render::Image secondary = runAndCapture(test_app, 1, viewport->ID);
    const std::array<int, 2> secondary_size = pixelSize(
        SDL_GetWindowFromID(static_cast<SDL_WindowID>(reinterpret_cast<std::intptr_t>(viewport->PlatformHandle))));
    EXPECT_EQ(secondary.width(), static_cast<u32>(secondary_size[0]));
    EXPECT_EQ(secondary.height(), static_cast<u32>(secondary_size[1]));
    EXPECT_EQ(secondary.atU8<4>(secondary.height() / 2, secondary.width() / 2), (std::array<u8, 4>{255, 0, 0, 255}));

    const render::Image main = runAndCapture(test_app, 1);
    const Eigen::Vector2f &dpi = test_app.getGUI()->dpi();
    const auto covered = main.atU8<4>(static_cast<u32>((floating_offset + (floating_size.y / 2)) * dpi.y()),
                                      static_cast<u32>((floating_offset + (floating_size.x / 2)) * dpi.x()));
    EXPECT_NE(covered, (std::array<u8, 4>{255, 0, 0, 255}));
}

TEST_F(UiRendererTest, ResizedWindowReconfiguresItsSurface) {
    SDL_Window *window = test_app.getGUI()->mainWindow().window();
    const render::Image original = runAndCapture(test_app, 2);
    ASSERT_TRUE(SDL_SetWindowSize(window, 640, 480)) << SDL_GetError();
    ASSERT_TRUE(SDL_SyncWindow(window)) << SDL_GetError();

    const render::Image resized = runAndCapture(test_app, 1);
    const std::array<int, 2> size = pixelSize(window);
    EXPECT_EQ(resized.width(), static_cast<u32>(size[0]));
    EXPECT_EQ(resized.height(), static_cast<u32>(size[1]));
    EXPECT_LT(resized.width(), original.width());
    EXPECT_LT(resized.height(), original.height());
}

} // namespace
} // namespace vernon
