#ifndef VERNON_ARCH_UI_SYSTEM_UI_RENDERER_H
#define VERNON_ARCH_UI_SYSTEM_UI_RENDERER_H

#include "imgui.h"
#include "render/texture/texture.h"
#include "utils/result.hpp"

#include <functional>
#include <memory>
#include <string>

struct SDL_Window;
struct SDL_GLContextState;

namespace vernon {

/// ImGui's renderer backend: draws every ImGui viewport into its window through a VernonRHI surface
/// (specs/render/frame_graph.md section 17).
class UiRenderer {
public:
    /// Receives an image that stays valid only during the call.
    using FrameReader = std::function<void(const render::Texture2D &)>;

    /// Installs a renderer in the current ImGui context, whose SDL3 platform backend must be initialized.
    /// `device_context` is the OpenGL context the RHI device runs on. Without `vsync` the main window presents as soon
    /// as it is drawn.
    static Result<std::unique_ptr<UiRenderer>, std::string> install(SDL_Window *main_window,
                                                                    SDL_GLContextState *device_context, bool vsync);
    UiRenderer(const UiRenderer &) = delete;
    UiRenderer &operator=(const UiRenderer &) = delete;
    /// Destroys the platform windows, the surfaces and the textures, then uninstalls itself.
    ~UiRenderer();

    /// Draws and presents the main viewport and every platform viewport. Runs after `ImGui::Render` and
    /// `ImGui::UpdatePlatformWindows`.
    Result<Unit, std::string> render();
    /// `reader` receives the image of the next frame `render` draws into `viewport`'s window, after the frame is
    /// submitted and before it is presented. A reader still waiting when its window is destroyed is dropped.
    void captureNextFrame(ImGuiID viewport, FrameReader reader);

    struct State;

private:
    explicit UiRenderer(std::unique_ptr<State> state);

    std::unique_ptr<State> state_;
};

/// The ImTextureID that draws `texture` in the current ImGui frame. The renderer keeps the texture alive until the
/// frame is drawn.
ImTextureID uiTexture(const render::Texture2D &texture);

} // namespace vernon

#endif
