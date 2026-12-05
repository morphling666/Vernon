#include "app/ui/ui_renderer.h"

#include "asset/asset_service.h"
#include "backends/device_buffer.h"
#include "backends/hal_error.h"
#include "backends/runtime.h"
#include "program/core/program_asset.h"
#include "render/frame/frame_values.h"
#include "render/frame/render_graph.h"
#include "render/texture/sampler_cache.h"
#include "render/texture/texture_binding.h"
#include "utils/format.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {
namespace {

constexpr const char *imgui_program = "pipelines/editor/imgui";
constexpr const char *geometry_group = "geometry.";
constexpr const char *image_parameter = "texture.image";
constexpr const char *sampler_parameter = "texture.sampler";
constexpr u32 vertex_usage = VERNON_HAL_BUFFER_STORAGE | VERNON_HAL_BUFFER_VERTEX;

/// imgui.py's `UiGeometry` attributes, one dense buffer each.
struct VertexColumn {
    const char *field;
    u64 width;
};
constexpr std::array<VertexColumn, 3> vertex_columns{{{"position", 2}, {"uv", 2}, {"color", 4}}};
constexpr u64 placeholder_floats = 4;
constexpr u32 surface_image_count = 2;
constexpr VernonClearColor window_clear{{0.4F, 0.4F, 0.4F, 1.0F}};
constexpr ImGuiBackendFlags renderer_flags = ImGuiBackendFlags_RendererHasVtxOffset |
                                             ImGuiBackendFlags_RendererHasTextures |
                                             ImGuiBackendFlags_RendererHasViewports;

static_assert(sizeof(ImDrawIdx) == sizeof(u32), "imgui_config.h must make ImGui's indices 32-bit");

using backend::halLastError;

/// The texture's resource address: unique while the texture lives, and every holder of a key also holds the resource.
ImTextureID textureKey(const render::Texture2D &texture) {
    return static_cast<ImTextureID>(reinterpret_cast<std::uintptr_t>(texture.resource().get()));
}

/// `requested` where the surface offers it. A mode that does not wait for vertical blank falls back to the other such
/// mode, which X11 and Wayland drivers often offer instead of IMMEDIATE, and then to FIFO, which every surface offers.
/// The fallback trades tearing for latency: MAILBOX never tears where IMMEDIATE may, and IMMEDIATE may tear where
/// MAILBOX would not. The UI only wants presents that do not wait; a host that needs exactly one of them must check
/// `present_modes` itself rather than reuse this.
VernonHalPresentMode offeredPresentMode(u32 offered, VernonHalPresentMode requested) {
    const auto offers = [offered](VernonHalPresentMode mode) { return (offered & (1U << mode)) != 0; };
    if (offers(requested) || requested == VERNON_HAL_PRESENT_FIFO) {
        return requested;
    }
    const VernonHalPresentMode other =
        requested == VERNON_HAL_PRESENT_IMMEDIATE ? VERNON_HAL_PRESENT_MAILBOX : VERNON_HAL_PRESENT_IMMEDIATE;
    return offers(other) ? other : VERNON_HAL_PRESENT_FIFO;
}

#if !defined(__APPLE__)
/// The native window of the video driver SDL runs on: one process may run X11 or Wayland on Linux.
Result<Unit, std::string> describeNativeWindow(SDL_Window *window, VernonHalSurfaceDescriptor &descriptor) {
    const SDL_PropertiesID properties = SDL_GetWindowProperties(window);
    const char *driver = SDL_GetCurrentVideoDriver();
    const std::string_view video_driver = driver != nullptr ? driver : "";
    if (video_driver == "x11") {
        descriptor.window_system = VERNON_HAL_WINDOW_SYSTEM_XLIB;
        descriptor.native.xlib.display =
            SDL_GetPointerProperty(properties, SDL_PROP_WINDOW_X11_DISPLAY_POINTER, nullptr);
        descriptor.native.xlib.window =
            static_cast<u64>(SDL_GetNumberProperty(properties, SDL_PROP_WINDOW_X11_WINDOW_NUMBER, 0));
        if (descriptor.native.xlib.display == nullptr || descriptor.native.xlib.window == 0) {
            return Err("SDL gives no X11 display and window for a window surface");
        }
        return Ok(unit);
    }
    if (video_driver == "wayland") {
        descriptor.window_system = VERNON_HAL_WINDOW_SYSTEM_WAYLAND;
        descriptor.native.wayland.display =
            SDL_GetPointerProperty(properties, SDL_PROP_WINDOW_WAYLAND_DISPLAY_POINTER, nullptr);
        descriptor.native.wayland.surface =
            SDL_GetPointerProperty(properties, SDL_PROP_WINDOW_WAYLAND_SURFACE_POINTER, nullptr);
        if (descriptor.native.wayland.display == nullptr || descriptor.native.wayland.surface == nullptr) {
            return Err("SDL gives no Wayland display and surface for a window surface");
        }
        return Ok(unit);
    }
    descriptor.native.win32_window = SDL_GetPointerProperty(properties, SDL_PROP_WINDOW_WIN32_HWND_POINTER, nullptr);
    if (descriptor.native.win32_window == nullptr) {
        return Err(utils::format("A device-owned window surface needs a Win32, X11 or Wayland window, not SDL's {}",
                                 video_driver));
    }
    return Ok(unit);
}
#endif

f32 colorChannel(ImU32 color, u32 shift) { return static_cast<f32>((color >> shift) & 0xFFU) / 255.0F; }

/// Writes `values` over the start of `buffer` in queue order, so frames already submitted still read what they were
/// submitted with. Values that do not fit replace it with a buffer of at least twice its size, which the sets and draws
/// of earlier frames keep alive while they need it.
template <typename T>
Result<Unit, std::string> stream(std::shared_ptr<backend::DeviceBuffer> &buffer, const std::vector<T> &values,
                                 u32 usage) {
    const usize byte_size = values.size() * sizeof(T);
    if (buffer != nullptr && buffer->byteSize() >= byte_size) {
        return buffer->write(0, values.data(), byte_size);
    }
    std::vector<T> grown(std::max(values.size(), buffer != nullptr ? 2 * buffer->byteSize() / sizeof(T) : 0));
    std::copy(values.begin(), values.end(), grown.begin());
    auto uploaded = backend::upload(grown, usage);
    if (!uploaded) {
        return Err(std::move(uploaded).unwrap_err());
    }
    buffer = std::move(uploaded).unwrap();
    return Ok(unit);
}

class WindowSurface;

} // namespace

struct UiRenderer::State {
    explicit State(VernonHalDevice *hal_device) : device(hal_device), samplers(hal_device) {}
    State(const State &) = delete;
    State &operator=(const State &) = delete;
    ~State();

    Result<const render::Texture2D *, std::string> texture(ImTextureID key) const;
    Result<Unit, std::string> updateTexture(ImTextureData &texture);
    Result<Unit, std::string> drawViewports();
    Result<Unit, std::string> drawViewport(const ImGuiViewport &viewport, WindowSurface &surface);

    VernonHalDevice *device{};
    SDL_GLContextState *device_context{};
    std::shared_ptr<program::ProgramExecutable> program;
    render::ImportedTextureStorage surface_images;
    render::SamplerCache samplers;
    program::ProgramSamplerBinding sampler;
    std::shared_ptr<backend::DeviceBuffer> placeholder_vertices;
    render::Texture2D placeholder_image;
    /// The textures ImGui asked for through ImTextureData, under the ImTextureID each was given.
    std::unordered_map<ImTextureID, render::Texture2D> managed_textures;
    /// The textures `uiTexture` registered for the frame being built.
    std::unordered_map<ImTextureID, render::Texture2D> frame_textures;
    /// Declared after every texture, so its frames finish before the textures they sample are released.
    std::unique_ptr<WindowSurface> main;
    std::unordered_map<ImGuiID, FrameReader> captures;
};

namespace {

/// One window's VernonHal surface and the RenderGraph that draws ImGui into it.
class WindowSurface {
public:
    static Result<std::unique_ptr<WindowSurface>, std::string> create(UiRenderer::State &state, SDL_Window *window,
                                                                      VernonHalPresentMode present_mode);
    WindowSurface(const WindowSurface &) = delete;
    WindowSurface &operator=(const WindowSurface &) = delete;
    ~WindowSurface();

    /// Draws and presents `draw_data`; a window without pixels draws nothing. A set `reader` receives the image and is
    /// reset.
    Result<Unit, std::string> draw(UiRenderer::State &state, const ImDrawData &draw_data,
                                   UiRenderer::FrameReader &reader);

private:
    struct CachedSet {
        std::shared_ptr<const program::ProgramSealedBindingSet> set;
        bool used{};
    };

    WindowSurface(SDL_Window *window, SDL_GLContextState *context, VernonHalPresentMode present_mode)
        : window_(window), context_(context), present_mode_(present_mode) {}

    Result<std::array<u32, 2>, std::string> windowExtent() const;
    Result<Unit, std::string> configure(std::array<u32, 2> extent);
    Result<Option<VernonHalSurfaceImage>, std::string> acquire();
    Result<Unit, std::string> drawImage(UiRenderer::State &state, const ImDrawData &draw_data,
                                        const VernonHalSurfaceImage &acquired, UiRenderer::FrameReader &reader);
    Result<Unit, std::string> drawAdopted(UiRenderer::State &state, const ImDrawData &draw_data,
                                          const render::Texture2D &image, UiRenderer::FrameReader &reader);
    Result<Unit, std::string> setProjection(const ImDrawData &draw_data);
    Result<program::ProgramGraphicsRecording, std::string> record(UiRenderer::State &state,
                                                                  const ImDrawData &draw_data);
    Result<std::shared_ptr<const program::ProgramSealedBindingSet>, std::string>
    textureSet(const UiRenderer::State &state, ImTextureID key);
    void dropUnusedSets();

    static void makeCurrent(void *user_data);
    static void swapInterval(void *user_data, i32 interval);
    static void swapBuffers(void *user_data);
    static void drawableSize(void *user_data, u32 *width, u32 *height);

    SDL_Window *window_;
    SDL_GLContextState *context_;
    VernonHalPresentMode present_mode_;
    VernonHalSurface *surface_{};
    /// The view whose CAMetalLayer a Metal surface presents to; it outlives `surface_`.
    SDL_MetalView metal_view_{};
    /// The configured image extent; zero until the first draw configures the surface.
    std::array<u32, 2> extent_{};
    std::unique_ptr<render::RenderGraph> graph_;
    render::GraphTexture target_;
    render::GraphPass pass_;
    std::shared_ptr<const program::ProgramGraphicsPipeline> pipeline_;
    /// Sealed for `pipeline_`, so each window seals its own.
    std::unordered_map<ImTextureID, CachedSet> texture_sets_;
    /// Each frame's vertices by column and indices, written with `stream`.
    std::array<std::shared_ptr<backend::DeviceBuffer>, vertex_columns.size()> vertex_buffers_;
    std::shared_ptr<backend::DeviceBuffer> index_buffer_;
};

Result<std::unique_ptr<WindowSurface>, std::string> WindowSurface::create(UiRenderer::State &state, SDL_Window *window,
                                                                          VernonHalPresentMode present_mode) {
    std::unique_ptr<WindowSurface> surface(new WindowSurface(window, state.device_context, present_mode));
    VernonOpenGLSurfaceCallbacks callbacks{};
    callbacks.struct_size = sizeof(callbacks);
    callbacks.user_data = surface.get();
    callbacks.make_current = makeCurrent;
    callbacks.swap_interval = swapInterval;
    callbacks.swap_buffers = swapBuffers;
    callbacks.drawable_size = drawableSize;
    VernonHalSurfaceDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    if (state.device_context != nullptr) {
        descriptor.native.opengl = &callbacks;
    } else {
#if defined(__APPLE__)
        surface->metal_view_ = SDL_Metal_CreateView(window);
        if (surface->metal_view_ == nullptr) {
            return Err(std::string("Failed to create a Metal view: ") + SDL_GetError());
        }
        descriptor.native.metal_layer = SDL_Metal_GetLayer(surface->metal_view_);
#else
        auto described = describeNativeWindow(window, descriptor);
        if (!described) {
            return Err(std::move(described).unwrap_err());
        }
#endif
    }
    if (vernonHalCreateSurface(state.device, &descriptor, &surface->surface_) != VERNON_HAL_OK) {
        surface->surface_ = nullptr;
        return Err(halLastError("Failed to create a window surface"));
    }
    VernonHalSurfaceCapabilities capabilities{};
    capabilities.struct_size = sizeof(capabilities);
    if (vernonHalSurfaceGetCapabilities(surface->surface_, &capabilities) != VERNON_HAL_OK) {
        return Err(halLastError("Failed to query a window surface"));
    }
    surface->present_mode_ = offeredPresentMode(capabilities.present_modes, present_mode);

    // Every draw binds its own geometry and texture sets over these.
    const render::PlaceholderBinder geometry = [&state](program::ProgramBindingSet &bindings,
                                                        const program::ProgramExecutable & /*program*/,
                                                        const std::string &prefix) -> Result<Unit, std::string> {
        for (const VertexColumn &column : vertex_columns) {
            auto bound = bindings.bind(prefix + geometry_group + column.field,
                                       program::table(state.placeholder_vertices, VERNON_DATA_F32, {1, column.width}));
            if (!bound) {
                return bound;
            }
        }
        return Ok(unit);
    };
    const render::PlaceholderBinder texture = [&state](program::ProgramBindingSet &bindings,
                                                       const program::ProgramExecutable & /*program*/,
                                                       const std::string &prefix) -> Result<Unit, std::string> {
        auto image = render::programImageBinding(state.placeholder_image);
        if (!image) {
            return Err(std::move(image).unwrap_err());
        }
        auto bound = bindings.bind(prefix + image_parameter, image.unwrap());
        if (!bound) {
            return bound;
        }
        return bindings.bind(prefix + sampler_parameter, state.sampler);
    };
    render::RenderGraphBuilder builder;
    surface->target_ =
        builder.importTexture("window", render::TextureDimension::Texture2D, render::TextureFormat::RGBA8UNorm);
    surface->pass_ =
        builder.addPass({"imgui", render::FrameStage::Overlay, imgui_program, none, render::GraphPassKind::Recorded})
            .perDraw(geometry_group, geometry)
            .perDraw("texture.", texture)
            .value("projection")
            .color({0, surface->target_, program::ProgramAttachmentLoadOperation::Clear, window_clear})
            .pass();
    // The extent is the window's once the first draw configures the surface.
    auto compiled = std::move(builder).compile({1, 1});
    if (!compiled) {
        return Err("the ImGui frame graph does not compile: " + compiled.unwrap_err());
    }
    surface->graph_ = std::move(compiled).unwrap();
    auto pipeline = surface->graph_->conform(surface->pass_, state.program);
    if (!pipeline) {
        return Err(std::move(pipeline).unwrap_err());
    }
    surface->pipeline_ = std::move(pipeline).unwrap();
    return Ok(std::move(surface));
}

WindowSurface::~WindowSurface() {
    if (graph_ != nullptr) {
        auto finished = graph_->finish();
        if (!finished) {
            VERNON_PANIC("An ImGui frame failed on the device: {}", finished.unwrap_err());
        }
    }
    if (surface_ != nullptr && vernonHalDestroySurface(surface_) != VERNON_HAL_OK) {
        VERNON_PANIC("Failed to destroy a window surface: {}", halLastError("unknown error"));
    }
    if (metal_view_ != nullptr) {
        SDL_Metal_DestroyView(metal_view_);
    }
}

Result<std::array<u32, 2>, std::string> WindowSurface::windowExtent() const {
    int width = 0;
    int height = 0;
    if (!SDL_GetWindowSizeInPixels(window_, &width, &height)) {
        return Err(std::string("Failed to query a window's size: ") + SDL_GetError());
    }
    return Ok(std::array<u32, 2>{static_cast<u32>(std::max(width, 0)), static_cast<u32>(std::max(height, 0))});
}

Result<Unit, std::string> WindowSurface::configure(std::array<u32, 2> extent) {
    VernonHalSurfaceConfiguration configuration{};
    configuration.struct_size = sizeof(configuration);
    configuration.format = VERNON_TEXTURE_RGBA8_UNORM;
    configuration.usage = VERNON_IMAGE_COLOR_ATTACHMENT | VERNON_IMAGE_TRANSFER_SOURCE;
    configuration.width = extent[0];
    configuration.height = extent[1];
    configuration.present_mode = present_mode_;
    configuration.image_count = surface_image_count;
    if (vernonHalSurfaceConfigure(surface_, &configuration) != VERNON_HAL_OK) {
        return Err(halLastError("Failed to configure a window surface"));
    }
    auto resized = graph_->resize(extent);
    if (!resized) {
        return resized;
    }
    extent_ = extent;
    return Ok(unit);
}

Result<Option<VernonHalSurfaceImage>, std::string> WindowSurface::acquire() {
    // X11 and Wayland return no presented image of a window they do not show, so a FIFO present to it would block
    // inside the driver; the HAL cannot tell, because Vulkan reports no window state. A Wayland compositor also stops
    // releasing images of a window it covers or moves to another workspace, which SDL reports as occluded.
    if ((SDL_GetWindowFlags(window_) & (SDL_WINDOW_HIDDEN | SDL_WINDOW_MINIMIZED | SDL_WINDOW_OCCLUDED)) != 0) {
        return Ok(Option<VernonHalSurfaceImage>(none));
    }
    // A window resized between the size query and the acquire reports out of date; the second attempt reconfigures,
    // at its new size if it has one.
    for (u32 attempt = 0; attempt < 2; ++attempt) {
        auto extent = windowExtent();
        if (!extent) {
            return Err(std::move(extent).unwrap_err());
        }
        if (extent.unwrap()[0] == 0 || extent.unwrap()[1] == 0) {
            return Ok(Option<VernonHalSurfaceImage>(none));
        }
        if (extent.unwrap() != extent_) {
            auto configured = configure(extent.unwrap());
            if (!configured) {
                return Err(std::move(configured).unwrap_err());
            }
        }
        VernonHalSurfaceImage image{};
        const VernonHalStatus status = vernonHalSurfaceAcquire(surface_, &image);
        if (status == VERNON_HAL_OK) {
            return Ok(Option<VernonHalSurfaceImage>(image));
        }
        if (status != VERNON_HAL_SURFACE_OUT_OF_DATE) {
            return Err(halLastError("Failed to acquire a window surface image"));
        }
        extent_ = {};
    }
    return Err("A window surface stayed out of date while its window was resized");
}

Result<Unit, std::string> WindowSurface::draw(UiRenderer::State &state, const ImDrawData &draw_data,
                                              UiRenderer::FrameReader &reader) {
    if (draw_data.DisplaySize.x <= 0.0F || draw_data.DisplaySize.y <= 0.0F) {
        return Ok(unit);
    }
    auto acquired = acquire();
    if (!acquired) {
        return Err(std::move(acquired).unwrap_err());
    }
    if (!acquired.unwrap()) {
        return Ok(unit);
    }
    auto drawn = drawImage(state, draw_data, *acquired.unwrap(), reader);
    // Present releases the image even when drawing failed, so the surface can still be configured and destroyed.
    const VernonHalStatus presented = vernonHalSurfacePresent(surface_);
    if (!drawn) {
        return drawn;
    }
    if (presented != VERNON_HAL_OK) {
        return Err(halLastError("Failed to present a window surface"));
    }
    return Ok(unit);
}

Result<Unit, std::string> WindowSurface::drawImage(UiRenderer::State &state, const ImDrawData &draw_data,
                                                   const VernonHalSurfaceImage &acquired,
                                                   UiRenderer::FrameReader &reader) {
    render::TextureDescriptor<2> descriptor;
    descriptor.size = extent_;
    descriptor.format = render::TextureFormat::RGBA8UNorm;
    descriptor.usage = render::TextureUsage::ColorAttachment | render::TextureUsage::TransferSource;
    render::Texture2D image;
    auto adopted = image.adoptTexture(state.surface_images, descriptor, acquired.image, acquired.view);
    if (!adopted) {
        return adopted;
    }
    auto drawn = drawAdopted(state, draw_data, image, reader);
    // Released before present, so every copy of the texture, wherever it was kept, stops naming the surface image.
    state.surface_images.release(image.storageHandle());
    return drawn;
}

Result<Unit, std::string> WindowSurface::drawAdopted(UiRenderer::State &state, const ImDrawData &draw_data,
                                                     const render::Texture2D &image, UiRenderer::FrameReader &reader) {
    auto projected = setProjection(draw_data);
    if (!projected) {
        return projected;
    }
    auto recording = record(state, draw_data);
    if (!recording) {
        return Err(std::move(recording).unwrap_err());
    }
    auto provided = graph_->provide(target_, image);
    auto recorded = provided ? graph_->record(pass_, std::move(recording).unwrap()) : std::move(provided);
    if (!recorded) {
        graph_->discard();
        return recorded;
    }
    auto invoked = graph_->invoke();
    if (!invoked) {
        return invoked;
    }
    if (reader) {
        std::exchange(reader, {})(image);
    }
    return Ok(unit);
}

Result<Unit, std::string> WindowSurface::setProjection(const ImDrawData &draw_data) {
    // Display pixels to normalized device coordinates, whose y = +1 is the image's top row.
    const f64 left = draw_data.DisplayPos.x;
    const f64 top = draw_data.DisplayPos.y;
    const f64 width = draw_data.DisplaySize.x;
    const f64 height = draw_data.DisplaySize.y;
    auto projection = render::packStruct(*graph_->program(pass_).findParameter("projection"),
                                         {{"scale", {2.0 / width, -2.0 / height}},
                                          {"translate", {-1.0 - (2.0 * left / width), 1.0 + (2.0 * top / height)}}});
    if (!projection) {
        return Err(std::move(projection).unwrap_err());
    }
    return graph_->setValue(pass_, "projection", projection.unwrap());
}

Result<program::ProgramGraphicsRecording, std::string> WindowSurface::record(UiRenderer::State &state,
                                                                             const ImDrawData &draw_data) {
    program::ProgramGraphicsRecording recording;
    if (draw_data.TotalVtxCount == 0 || draw_data.TotalIdxCount == 0) {
        dropUnusedSets();
        return Ok(std::move(recording));
    }
    const auto vertex_count = static_cast<u64>(draw_data.TotalVtxCount);
    std::array<std::vector<f32>, vertex_columns.size()> columns;
    for (usize column = 0; column < columns.size(); ++column) {
        columns[column].reserve(vertex_count * vertex_columns[column].width);
    }
    std::vector<u32> indices;
    indices.reserve(static_cast<usize>(draw_data.TotalIdxCount));
    for (const ImDrawList *list : draw_data.CmdLists) {
        for (const ImDrawVert &vertex : list->VtxBuffer) {
            columns[0].insert(columns[0].end(), {vertex.pos.x, vertex.pos.y});
            columns[1].insert(columns[1].end(), {vertex.uv.x, vertex.uv.y});
            columns[2].insert(columns[2].end(),
                              {colorChannel(vertex.col, IM_COL32_R_SHIFT), colorChannel(vertex.col, IM_COL32_G_SHIFT),
                               colorChannel(vertex.col, IM_COL32_B_SHIFT), colorChannel(vertex.col, IM_COL32_A_SHIFT)});
        }
        indices.insert(indices.end(), list->IdxBuffer.begin(), list->IdxBuffer.end());
    }
    program::ProgramBindingSet geometry(state.program);
    for (usize column = 0; column < columns.size(); ++column) {
        auto streamed = stream(vertex_buffers_[column], columns[column], vertex_usage);
        if (!streamed) {
            return Err(std::move(streamed).unwrap_err());
        }
        auto bound = geometry.bind(
            std::string(geometry_group) + vertex_columns[column].field,
            program::table(vertex_buffers_[column], VERNON_DATA_F32, {vertex_count, vertex_columns[column].width}));
        if (!bound) {
            return Err(std::move(bound).unwrap_err());
        }
    }
    auto streamed = stream(index_buffer_, indices, VERNON_HAL_BUFFER_INDEX);
    if (!streamed) {
        return Err(std::move(streamed).unwrap_err());
    }
    auto sealed = geometry.seal(pipeline_);
    if (!sealed) {
        return Err(std::move(sealed).unwrap_err());
    }
    recording.bindPipeline(pipeline_);
    recording.bindSet(std::move(sealed).unwrap());

    program::ProgramIndexBinding index;
    index.buffer = index_buffer_->handle();
    index.byte_size = indices.size() * sizeof(u32);
    index.retained_resource = index_buffer_;
    const ImVec2 origin = draw_data.DisplayPos;
    const ImVec2 scale = draw_data.FramebufferScale;
    ImTextureID bound_texture = ImTextureID_Invalid;
    usize list_vertex_offset = 0;
    usize list_index_offset = 0;
    for (const ImDrawList *list : draw_data.CmdLists) {
        for (const ImDrawCmd &command : list->CmdBuffer) {
            if (command.UserCallback != nullptr) {
                // Pipeline, sets and scissor are set before every draw, so there is no render state to reset.
                if (command.UserCallback == ImDrawCallback_ResetRenderState) {
                    continue;
                }
                return Err("ImGui draw callbacks are not supported by the VernonHal UI renderer");
            }
            const auto clip = [](f32 value, f32 offset, f32 factor, u32 limit) {
                return static_cast<u32>(std::clamp((value - offset) * factor, 0.0F, static_cast<f32>(limit)));
            };
            const u32 left = clip(command.ClipRect.x, origin.x, scale.x, extent_[0]);
            const u32 top = clip(command.ClipRect.y, origin.y, scale.y, extent_[1]);
            const u32 right = clip(command.ClipRect.z, origin.x, scale.x, extent_[0]);
            const u32 bottom = clip(command.ClipRect.w, origin.y, scale.y, extent_[1]);
            if (command.ElemCount == 0 || right <= left || bottom <= top) {
                continue;
            }
            const ImTextureID key = command.GetTexID();
            if (key != bound_texture) {
                auto set = textureSet(state, key);
                if (!set) {
                    return Err(std::move(set).unwrap_err());
                }
                recording.bindSet(std::move(set).unwrap());
                bound_texture = key;
            }
            recording.setScissor({left, top, right - left, bottom - top});
            program::ProgramIndexedDraw draw;
            draw.index = index;
            draw.index.index_count = command.ElemCount;
            draw.first_index_byte_offset = (list_index_offset + command.IdxOffset) * sizeof(ImDrawIdx);
            draw.base_vertex = static_cast<i32>(list_vertex_offset + command.VtxOffset);
            recording.drawIndexed(std::move(draw));
        }
        list_vertex_offset += static_cast<usize>(list->VtxBuffer.Size);
        list_index_offset += static_cast<usize>(list->IdxBuffer.Size);
    }
    dropUnusedSets();
    return Ok(std::move(recording));
}

Result<std::shared_ptr<const program::ProgramSealedBindingSet>, std::string>
WindowSurface::textureSet(const UiRenderer::State &state, ImTextureID key) {
    auto cached = texture_sets_.find(key);
    if (cached != texture_sets_.end()) {
        cached->second.used = true;
        return Ok(cached->second.set);
    }
    auto texture = state.texture(key);
    if (!texture) {
        return Err(std::move(texture).unwrap_err());
    }
    auto image = render::programImageBinding(*texture.unwrap());
    if (!image) {
        return Err(std::move(image).unwrap_err());
    }
    program::ProgramBindingSet set(state.program);
    auto bound = set.bind(image_parameter, image.unwrap());
    if (!bound) {
        return Err(std::move(bound).unwrap_err());
    }
    bound = set.bind(sampler_parameter, state.sampler);
    if (!bound) {
        return Err(std::move(bound).unwrap_err());
    }
    auto sealed = set.seal(pipeline_);
    if (!sealed) {
        return Err(std::move(sealed).unwrap_err());
    }
    texture_sets_.emplace(key, CachedSet{sealed.unwrap(), true});
    return Ok(std::move(sealed).unwrap());
}

void WindowSurface::dropUnusedSets() {
    for (auto entry = texture_sets_.begin(); entry != texture_sets_.end();) {
        if (std::exchange(entry->second.used, false)) {
            ++entry;
        } else {
            entry = texture_sets_.erase(entry);
        }
    }
}

void WindowSurface::makeCurrent(void *user_data) {
    const auto *surface = static_cast<const WindowSurface *>(user_data);
    SDL_GL_MakeCurrent(surface->window_, surface->context_);
}

// SDL sets the interval of the current context, which is this surface's: the HAL makes it current first.
void WindowSurface::swapInterval(void * /*user_data*/, i32 interval) { SDL_GL_SetSwapInterval(interval); }

void WindowSurface::swapBuffers(void *user_data) {
    SDL_GL_SwapWindow(static_cast<const WindowSurface *>(user_data)->window_);
}

void WindowSurface::drawableSize(void *user_data, u32 *width, u32 *height) {
    auto extent = static_cast<const WindowSurface *>(user_data)->windowExtent();
    const std::array<u32, 2> size = extent ? extent.unwrap() : std::array<u32, 2>{};
    *width = size[0];
    *height = size[1];
}

UiRenderer::State &installedState() {
    auto *state = static_cast<UiRenderer::State *>(ImGui::GetIO().BackendRendererUserData);
    if (state == nullptr) {
        VERNON_PANIC("The current ImGui context has no UiRenderer");
    }
    return *state;
}

void createWindow(ImGuiViewport *viewport) {
    SDL_Window *window =
        SDL_GetWindowFromID(static_cast<SDL_WindowID>(reinterpret_cast<std::intptr_t>(viewport->PlatformHandle)));
    auto surface = WindowSurface::create(installedState(), window, VERNON_HAL_PRESENT_IMMEDIATE);
    if (!surface) {
        VERNON_PANIC("Failed to create an ImGui viewport's surface: {}", surface.unwrap_err());
    }
    viewport->RendererUserData = std::move(surface).unwrap().release();
}

void destroyWindow(ImGuiViewport *viewport) {
    installedState().captures.erase(viewport->ID);
    delete static_cast<WindowSurface *>(viewport->RendererUserData);
    viewport->RendererUserData = nullptr;
}

} // namespace

UiRenderer::State::~State() = default;

Result<const render::Texture2D *, std::string> UiRenderer::State::texture(ImTextureID key) const {
    auto frame = frame_textures.find(key);
    if (frame != frame_textures.end()) {
        return Ok(&frame->second);
    }
    auto managed = managed_textures.find(key);
    if (managed != managed_textures.end()) {
        return Ok(&managed->second);
    }
    return Err("ImGui draws texture " + std::to_string(key) + ", which uiTexture did not register this frame");
}

Result<Unit, std::string> UiRenderer::State::updateTexture(ImTextureData &texture) {
    switch (texture.Status) {
    case ImTextureStatus_WantCreate: {
        if (texture.Format != ImTextureFormat_RGBA32) {
            return Err("ImGui textures must be RGBA32");
        }
        render::TextureDescriptor<2> descriptor;
        descriptor.size = {static_cast<u32>(texture.Width), static_cast<u32>(texture.Height)};
        descriptor.format = render::TextureFormat::RGBA8UNorm;
        render::Texture2DUploadDescriptor upload;
        upload.size = descriptor.size;
        upload.data = texture.GetPixels();
        render::Texture2D created;
        auto result = created.createTexture(render::defaultResidentStorage(), descriptor, {&upload, 1});
        if (!result) {
            return result;
        }
        const ImTextureID key = textureKey(created);
        managed_textures.emplace(key, std::move(created));
        texture.SetTexID(key);
        texture.SetStatus(ImTextureStatus_OK);
        return Ok(unit);
    }
    case ImTextureStatus_WantUpdates: {
        auto managed = managed_textures.find(texture.TexID);
        if (managed == managed_textures.end()) {
            return Err("ImGui updates texture " + std::to_string(texture.TexID) + ", which it never created");
        }
        // Uploads read tightly packed rows, and an update rectangle is narrower than the texture.
        std::vector<std::vector<u8>> rows(static_cast<usize>(texture.Updates.Size));
        std::vector<render::Texture2DUploadDescriptor> uploads(rows.size());
        const usize pixel_bytes = static_cast<usize>(texture.BytesPerPixel);
        for (usize index = 0; index < rows.size(); ++index) {
            const ImTextureRect &rect = texture.Updates[static_cast<int>(index)];
            const usize row_bytes = rect.w * pixel_bytes;
            rows[index].resize(row_bytes * rect.h);
            for (u32 row = 0; row < rect.h; ++row) {
                std::memcpy(rows[index].data() + (row * row_bytes),
                            texture.GetPixelsAt(rect.x, rect.y + static_cast<int>(row)), row_bytes);
            }
            uploads[index].offset = {rect.x, rect.y};
            uploads[index].size = {rect.w, rect.h};
            uploads[index].data = rows[index].data();
        }
        auto uploaded = managed->second.uploadTexture({uploads.data(), uploads.size()});
        if (!uploaded) {
            return uploaded;
        }
        texture.SetStatus(ImTextureStatus_OK);
        return Ok(unit);
    }
    case ImTextureStatus_WantDestroy:
        // Draws already recorded retain the texture until their frames retire.
        managed_textures.erase(texture.TexID);
        texture.SetTexID(ImTextureID_Invalid);
        texture.SetStatus(ImTextureStatus_Destroyed);
        return Ok(unit);
    case ImTextureStatus_OK:
    case ImTextureStatus_Destroyed:
        return Ok(unit);
    }
    return Ok(unit);
}

Result<Unit, std::string> UiRenderer::State::drawViewports() {
    auto drawn = drawViewport(*ImGui::GetMainViewport(), *main);
    if (!drawn) {
        return drawn;
    }
    const ImGuiPlatformIO &platform_io = ImGui::GetPlatformIO();
    for (int index = 1; index < platform_io.Viewports.Size; ++index) {
        const ImGuiViewport *viewport = platform_io.Viewports[index];
        auto *surface = static_cast<WindowSurface *>(viewport->RendererUserData);
        if ((viewport->Flags & ImGuiViewportFlags_IsMinimized) != 0 || surface == nullptr) {
            continue;
        }
        drawn = drawViewport(*viewport, *surface);
        if (!drawn) {
            return drawn;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> UiRenderer::State::drawViewport(const ImGuiViewport &viewport, WindowSurface &surface) {
    if (viewport.DrawData == nullptr || !viewport.DrawData->Valid) {
        return Ok(unit);
    }
    // A frame that draws nothing leaves its reader waiting for the next one.
    FrameReader reader;
    auto capture = captures.find(viewport.ID);
    if (capture != captures.end()) {
        reader = std::move(capture->second);
        captures.erase(capture);
    }
    auto drawn = surface.draw(*this, *viewport.DrawData, reader);
    if (reader) {
        captures.emplace(viewport.ID, std::move(reader));
    }
    return drawn;
}

UiRenderer::UiRenderer(std::unique_ptr<State> state) : state_(std::move(state)) {}

Result<std::unique_ptr<UiRenderer>, std::string> UiRenderer::install(SDL_Window *main_window,
                                                                     SDL_GLContextState *device_context, bool vsync) {
    ImGuiIO &io = ImGui::GetIO();
    if (io.BackendRendererUserData != nullptr) {
        return Err("The current ImGui context already has a renderer");
    }
    auto state = std::make_unique<State>(backend::Runtime::halDevice());
    state->device_context = device_context;
    auto asset = asset::AssetService::load<program::ProgramAsset>(imgui_program);
    if (!asset) {
        return Err("the UI renderer needs Program " + std::string(imgui_program) + ": " + asset.unwrap_err());
    }
    auto program = asset.unwrap()->resolve();
    if (!program) {
        return Err(std::move(program).unwrap_err());
    }
    state->program = std::move(program).unwrap();
    auto sampler = state->samplers.acquire(render::clampedLinearSampler());
    if (!sampler) {
        return Err(std::move(sampler).unwrap_err());
    }
    state->sampler.sampler = *sampler.unwrap();
    state->sampler.retained_resource = sampler.unwrap();
    auto placeholder = backend::upload(std::vector<f32>(placeholder_floats, 0.0F), vertex_usage);
    if (!placeholder) {
        return Err(std::move(placeholder).unwrap_err());
    }
    state->placeholder_vertices = std::move(placeholder).unwrap();
    const std::array<u8, 4> white{255, 255, 255, 255};
    render::Texture2DUploadDescriptor upload;
    upload.data = white.data();
    auto created = state->placeholder_image.createTexture(render::defaultResidentStorage(),
                                                          render::TextureDescriptor<2>{}, {&upload, 1});
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    auto main =
        WindowSurface::create(*state, main_window, vsync ? VERNON_HAL_PRESENT_FIFO : VERNON_HAL_PRESENT_IMMEDIATE);
    if (!main) {
        return Err(std::move(main).unwrap_err());
    }
    state->main = std::move(main).unwrap();

    io.BackendRendererUserData = state.get();
    io.BackendRendererName = "vernon_hal";
    io.BackendFlags |= renderer_flags;
    ImGuiPlatformIO &platform_io = ImGui::GetPlatformIO();
    platform_io.Renderer_CreateWindow = createWindow;
    platform_io.Renderer_DestroyWindow = destroyWindow;
    return Ok(std::unique_ptr<UiRenderer>(new UiRenderer(std::move(state))));
}

UiRenderer::~UiRenderer() {
    ImGui::DestroyPlatformWindows();
    for (ImTextureData *texture : ImGui::GetPlatformIO().Textures) {
        if (texture->RefCount == 1) {
            state_->managed_textures.erase(texture->TexID);
            texture->SetTexID(ImTextureID_Invalid);
            texture->SetStatus(ImTextureStatus_Destroyed);
        }
    }
    ImGuiIO &io = ImGui::GetIO();
    io.BackendRendererUserData = nullptr;
    io.BackendRendererName = nullptr;
    io.BackendFlags &= ~renderer_flags;
    ImGuiPlatformIO &platform_io = ImGui::GetPlatformIO();
    platform_io.Renderer_CreateWindow = nullptr;
    platform_io.Renderer_DestroyWindow = nullptr;
}

Result<Unit, std::string> UiRenderer::render() {
    for (ImTextureData *texture : ImGui::GetPlatformIO().Textures) {
        auto updated = state_->updateTexture(*texture);
        if (!updated) {
            return updated;
        }
    }
    auto drawn = state_->drawViewports();
    // Released even when drawing fails, so a failed frame keeps no texture alive.
    state_->frame_textures.clear();
    return drawn;
}

void UiRenderer::captureNextFrame(ImGuiID viewport, FrameReader reader) {
    state_->captures[viewport] = std::move(reader);
}

ImTextureID uiTexture(const render::Texture2D &texture) {
    if (!texture.valid()) {
        VERNON_PANIC("uiTexture needs a valid texture");
    }
    const ImTextureID key = textureKey(texture);
    installedState().frame_textures.emplace(key, texture);
    return key;
}

} // namespace vernon
