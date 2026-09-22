#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "logger/logger.h"
#include "program/core/program_invocation.h"
#include "render/pass/environment_pass.h"
#include "scene/scene.h"
#include <array>
#include <memory>

namespace vernon {
namespace render {
namespace {

constexpr std::array<f32, 108> skybox_vertices = {
    1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f, 1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  -1.0f, 1.0f,
    -1.0f, -1.0f, -1.0f, -1.0f, 1.0f,  -1.0f, -1.0f, -1.0f, -1.0f, 1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f, -1.0f, 1.0f,
    1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f, 1.0f,  -1.0f, 1.0f,  1.0f,  -1.0f, 1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  1.0f,
    -1.0f, 1.0f,  1.0f,  -1.0f, 1.0f,  -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f,  1.0f,  -1.0f, -1.0f, 1.0f,
    -1.0f, -1.0f, -1.0f, -1.0f, 1.0f,  1.0f,  -1.0f, 1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f, 1.0f,  1.0f,  1.0f,  1.0f,
    1.0f,  1.0f,  1.0f,  1.0f,  1.0f,  -1.0f, 1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f, 1.0f,  -1.0f, -1.0f, -1.0f, -1.0f,
    1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f, -1.0f, 1.0f,  1.0f,  -1.0f, -1.0f, 1.0f,  -1.0f,
};

} // namespace

void RenderPass::renderQuad() {
    GLuint quad_vao;
    GLuint quad_vbo;
    float quadVertices[] = {
        // positions        // texture Coords
        -1.0f, 1.0f, 0.0f, 0.0f, 1.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
        1.0f,  1.0f, 0.0f, 1.0f, 1.0f, 1.0f,  -1.0f, 0.0f, 1.0f, 0.0f,
    };
    // setup plane VAO
    glGenVertexArrays(1, &quad_vao);
    glGenBuffers(1, &quad_vbo);
    glBindVertexArray(quad_vao);
    glBindBuffer(GL_ARRAY_BUFFER, quad_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(quadVertices), &quadVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)(3 * sizeof(float)));
    glBindVertexArray(quad_vao);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);

    glDeleteVertexArrays(1, &quad_vao);
    glDeleteBuffers(1, &quad_vbo);
}

EnvironmentPass::EnvironmentPass(RenderContext *ctx) : RenderPass("Environment Pass"), context(ctx) {
    shader = *asset::AssetService::load<Shader>("Scene").unwrap();
    int unique_id = 0;
    float half_grid_size = 10.0f;
    float stride = 0.2;
    for (float z = -half_grid_size; z < half_grid_size + stride / 2.0; z += stride) {
        // horizental line
        lines_buffer.emplace_back(-half_grid_size);
        lines_buffer.emplace_back(0.0);
        lines_buffer.emplace_back(z);

        lines_buffer.emplace_back(half_grid_size);
        lines_buffer.emplace_back(0.0);
        lines_buffer.emplace_back(z);
        // vertical line
        lines_buffer.emplace_back(z);
        lines_buffer.emplace_back(0.0);
        lines_buffer.emplace_back(-half_grid_size);

        lines_buffer.emplace_back(z);
        lines_buffer.emplace_back(0.0);
        lines_buffer.emplace_back(half_grid_size);

        if (std::abs(z) < 1e-4) {
            center_lines_element_id.emplace_back(unique_id);
            center_lines_element_id.emplace_back(unique_id + 1);
            center_lines_element_id.emplace_back(unique_id + 2);
            center_lines_element_id.emplace_back(unique_id + 3);
        } else {
            lines_element_id.emplace_back(unique_id);
            lines_element_id.emplace_back(unique_id + 1);
            lines_element_id.emplace_back(unique_id + 2);
            lines_element_id.emplace_back(unique_id + 3);
        }
        unique_id += 4;
    }
}

void EnvironmentPass::render() {
    Scene *scene = context->scene;
    shader.shaderBind();
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader.SetUniformLocation((void *)camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader.SetUniformLocation((void *)model.data(), UniformType::Matrix4, 1, "model");
    shader.SetUniformLocation((void *)camera->view().data(), UniformType::Matrix4, 1, "view");
    Eigen::Vector3f color(0.3, 0.3, 0.3);
    shader.SetUniformLocation(color.data(), UniformType::Vector3, 1, "color");

    GLuint VBO, VAO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, lines_buffer.size() * sizeof(float), lines_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    glEnableVertexAttribArray(0);

    GLuint EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, lines_element_id.size() * sizeof(int), lines_element_id.data(),
                 GL_STATIC_DRAW);
    glDrawElements(GL_LINES, lines_element_id.size(), GL_UNSIGNED_INT, 0);
    glDeleteBuffers(1, &EBO);

    color = Eigen::Vector3f(0.0, 0.0, 0.0);
    shader.SetUniformLocation(color.data(), UniformType::Vector3, 1, "color");
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, center_lines_element_id.size() * sizeof(int), center_lines_element_id.data(),
                 GL_STATIC_DRAW);
    glDrawElements(GL_LINES, center_lines_element_id.size(), GL_UNSIGNED_INT, 0);
    glDeleteBuffers(1, &EBO);

    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    shader.shaderRelease();
}

CubeMapEnvironmentPass::CubeMapEnvironmentPass(RenderContext *ctx, TextureCubeMap cube_map)
    : RenderPass("Cubemap Pass"), context_(ctx), texture_(std::move(cube_map)) {
    initializePipeline();
}

CubeMapEnvironmentPass::CubeMapEnvironmentPass(RenderContext *ctx, const std::string &asset_id)
    : RenderPass("Cubemap Pass"), context_(ctx) {
    initializePipeline();
    auto loaded = setCubeMap(asset_id);
    if (!loaded) {
        VERNON_PANIC("Failed to load CubeMap asset '{}': {}", asset_id, loaded.unwrap_err());
    }
}

void CubeMapEnvironmentPass::requireBinding(Result<Unit, std::string> bound) {
    if (!bound) {
        VERNON_PANIC("Failed to bind CubeMap Program: {}", std::move(bound).unwrap_err());
    }
}

void CubeMapEnvironmentPass::initializePipeline() {
    auto asset = asset::AssetService::load<program::ProgramAsset>(program_asset_id);
    if (!asset) {
        VERNON_PANIC("Failed to load CubeMap Program '{}': {}", program_asset_id, asset.unwrap_err());
    }
    auto resolved = asset.unwrap()->resolve();
    if (!resolved) {
        VERNON_PANIC("Failed to resolve CubeMap Program '{}': {}", program_asset_id, resolved.unwrap_err());
    }
    program_ = std::move(resolved).unwrap();

    AttributeStream stream;
    stream.layout.stride = 3 * sizeof(float);
    stream.layout.count = vertex_count;
    stream.base_ptr = skybox_vertices.data();
    skybox_buffer_.createStreamBuffer(stream);
    if (texture_.valid()) {
        requireBinding(initializeBindings());
    }
}

void CubeMapEnvironmentPass::setCubeMap(TextureCubeMap cube_map) {
    requireBinding(replaceCubeMap(std::move(cube_map)));
}

Result<Unit, std::string> CubeMapEnvironmentPass::setCubeMap(const std::string &asset_id) {
    auto loaded = asset::AssetService::load<TextureCubeMap>(asset_id);
    if (!loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    return replaceCubeMap(*std::move(loaded).unwrap());
}

Result<Unit, std::string> CubeMapEnvironmentPass::replaceCubeMap(TextureCubeMap cube_map) {
    if (bindings_ != nullptr) {
        auto view = cube_map.deviceViewHandle();
        if (!view) {
            return Err(std::move(view).unwrap_err());
        }
        program::ProgramImageBinding image;
        image.view = view.unwrap();
        image.dimension = VERNON_TEXTURE_CUBE;
        image.retained_resource = std::make_shared<TextureCubeMap>(cube_map);
        auto updated = bindings_->update("cubeMap", image);
        if (!updated) {
            return updated;
        }
        texture_ = std::move(cube_map);
        return Ok(unit);
    }
    texture_ = std::move(cube_map);
    return initializeBindings();
}

Result<Unit, std::string> CubeMapEnvironmentPass::initializeBindings() {
    if (program_ == nullptr || !skybox_buffer_.valid() || !texture_.valid()) {
        return Err("CubeMap Program bindings require initialized resources");
    }
    auto next = std::make_unique<program::ProgramBindingSet>(program_);
    program::ProgramBufferBinding position_binding;
    position_binding.buffer = skybox_buffer_.bufferHandle();
    position_binding.dtype = VERNON_DATA_F32;
    position_binding.access = VERNON_ACCESS_READ;
    position_binding.shape = {vertex_count, 3};
    position_binding.byte_strides = {3 * sizeof(float), sizeof(float)};
    position_binding.byte_size = skybox_buffer_.byteSize();
    position_binding.retained_resource = std::make_shared<StreamBufferObject>(skybox_buffer_);
    auto position = next->bind("aPos", position_binding);
    if (!position) {
        return position;
    }
    auto view_handle = texture_.deviceViewHandle();
    if (!view_handle) {
        return Err(std::move(view_handle).unwrap_err());
    }
    program::ProgramImageBinding cube_map_binding;
    cube_map_binding.view = view_handle.unwrap();
    cube_map_binding.dimension = VERNON_TEXTURE_CUBE;
    cube_map_binding.retained_resource = std::make_shared<TextureCubeMap>(texture_);
    auto cube_map = next->bind("cubeMap", cube_map_binding);
    if (!cube_map) {
        return cube_map;
    }
    const Eigen::Matrix4f identity = Eigen::Matrix4f::Identity();
    auto view = next->bind("view", identity);
    if (!view) {
        return view;
    }
    auto projection = next->bind("projection", identity);
    if (!projection) {
        return projection;
    }
    auto model = next->bind("model", identity);
    if (!model) {
        return model;
    }
    bindings_ = std::move(next);
    return Ok(unit);
}

void CubeMapEnvironmentPass::render() {
    Scene *scene = context_->scene;
#ifndef IMGUI_IMPL_OPENGL_ES3
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
#endif
    // Old editor cubemap prolog: framebuffer.bind() + glClear(COLOR|DEPTH).
    // Shadow leaves the Scene Immediate scope rebound via resume in prolog;
    // clear here so cubemap/forward start from the same opaque black + depth.
    {
        const float clear_color[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        const float clear_depth = 1.0f;
        glDisable(GL_SCISSOR_TEST);
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glDepthMask(GL_TRUE);
        glClearBufferfv(GL_COLOR, 0, clear_color);
        glClearBufferfv(GL_DEPTH, 0, &clear_depth);
    }
    glDepthFunc(GL_LEQUAL); // change depth function so depth test passes when
                            // values are equal to depth buffer's content
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f new_view = camera->view();
    // remove translate vector
    new_view.col(3).setZero();

    if (bindings_ == nullptr) {
        VERNON_PANIC("CubeMap Program bindings are not initialized");
    }
    requireBinding(bindings_->update("view", new_view));
    requireBinding(bindings_->update("projection", camera->projection()));
    program::ProgramInvocation invocation(*bindings_);
    Texture2D target = scene->renderTarget().color(0);
    auto target_view = target.deviceViewHandle();
    if (!target_view) {
        VERNON_PANIC("Failed to resolve CubeMap target: {}", target_view.unwrap_err());
    }
    program::ProgramColorTargetBinding color_target;
    color_target.location = 0;
    color_target.view = target_view.unwrap();
    color_target.extent = target.descriptor().size;
    color_target.retained_resource = std::make_shared<Texture2D>(target);
    requireBinding(invocation.target(std::move(color_target)));
    requireBinding(invocation.setVertexCount(vertex_count));
    auto invoked = invocation.invoke();
    if (!invoked) {
        VERNON_PANIC("Failed to invoke CubeMap Program: {}", invoked.unwrap_err());
    }

    // VernonRuntime uses an internal target for reflected outputs. Resume the
    // enclosing Engine rendering scope before the following render-graph pass.
    if (backend::Runtime::immediate().active()) {
        auto resumed = backend::Runtime::immediate().resume();
        if (!resumed) {
            VERNON_PANIC("Failed to resume Scene render target: {}", resumed.unwrap_err());
        }
    }
    // Program clobbers shared GL state (depth/blend/scissor). Restore what
    // RenderSystem set for subsequent Engine passes — old Framebuffer::bind()
    // did not, but legacy cubemap never went through Program either.
    glDisable(GL_SCISSOR_TEST);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
}

} // namespace render
} // namespace vernon
