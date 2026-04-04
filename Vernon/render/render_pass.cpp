#include "logger/logger.h"
#include "scene/assets.h"
#include "scene/scene.h"
#include <memory>

namespace vernon {

CLASS_REGISTER(render::Sampler2D)

namespace render {

Sampler2D::Sampler2D(const std::string &path) {
    tex_name = path;
    sampler = -1;
    texture.createTexture(path);
}

UniformAttribute::UniformAttribute() {}

UniformAttribute::UniformAttribute(UniformType type_, int count_, void *ptr_) {
    type = type_;
    count = count_;
    ptr = ptr_;
}

UniformAttribute::UniformAttribute(const UniformAttribute &attr) {
    type = attr.type;
    name = attr.name;
    count = attr.count;
    ptr = attr.ptr;
    value = attr.value;
}

UniformAttribute &UniformAttribute::operator=(const UniformAttribute &attr) {
    type = attr.type;
    name = attr.name;
    count = attr.count;
    ptr = attr.ptr;
    value = attr.value;
    return *this;
}

void RenderPass::render() {}

void RenderPass::renderQuad() {
    GLuint quad_vao;
    GLuint quad_vbo;
    float quadVertices[] = {
        // positions        // texture Coords
        -1.0f, 1.0f, 0.0f, 0.0f, 1.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f,
        1.0f,  1.0f, 0.0f, 1.0f, 1.0f, 1.0f,  -1.0f, 0.0f, 1.0f, 0.0f,
    };
    // setup plane VAO
    VernonOpenGLBackend.glGenVertexArrays(1, &quad_vao);
    VernonOpenGLBackend.glGenBuffers(1, &quad_vbo);
    VernonOpenGLBackend.glBindVertexArray(quad_vao);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, quad_vbo);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, sizeof(quadVertices), &quadVertices, GL_STATIC_DRAW);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(1);
    VernonOpenGLBackend.glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void *)(3 * sizeof(float)));
    VernonOpenGLBackend.glBindVertexArray(quad_vao);
    VernonOpenGLBackend.glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    VernonOpenGLBackend.glBindVertexArray(0);

    VernonOpenGLBackend.glDeleteVertexArrays(1, &quad_vao);
    VernonOpenGLBackend.glDeleteBuffers(1, &quad_vbo);
}

EnvironmentPass::EnvironmentPass(RenderContext *ctx) : RenderPass("Environment Pass"), context(ctx) {
    std::string vert = vernon_base_dir + "shaders/scene.vert";
    std::string frag = vernon_base_dir + "shaders/scene.frag";
    shader.shaderInit(vert, frag);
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
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, lines_buffer.size() * sizeof(float), lines_buffer.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);

    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, lines_element_id.size() * sizeof(int),
                                     lines_element_id.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINES, lines_element_id.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);

    color = Eigen::Vector3f(0.0, 0.0, 0.0);
    shader.SetUniformLocation(color.data(), UniformType::Vector3, 1, "color");
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, center_lines_element_id.size() * sizeof(int),
                                     center_lines_element_id.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINES, center_lines_element_id.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);

    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    shader.shaderRelease();
}

CubeMapEnvironmentPass::CubeMapEnvironmentPass(RenderContext *ctx, const std::array<std::string, 6> &paths)
    : RenderPass("Cubemap Pass"), context(ctx) {
    shader = assets_manager.getShaderByName("CubeMap");
    texture.createTexture(paths);
    // texture.loadCubeMapPixels(paths, env_wh, env_pixels);
    // prt.init(env_wh.first, env_wh.second);
    // light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::setCubeMap(const std::array<std::string, 6> &paths) {
    texture.createTexture(paths);
    // texture.loadCubeMapPixels(paths, env_wh, env_pixels);
    // prt.init(env_wh.first, env_wh.second);
    // light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::render() {
    Scene *scene = context->scene;
#ifndef IMGUI_IMPL_OPENGL_ES3
    VernonOpenGLBackend.glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
#endif
    GLuint skyboxVAO, skyboxVBO;
    VernonOpenGLBackend.glGenVertexArrays(1, &skyboxVAO);
    VernonOpenGLBackend.glGenBuffers(1, &skyboxVBO);
    VernonOpenGLBackend.glBindVertexArray(skyboxVAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, skyboxVBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, sizeof(skyboxVertices), &skyboxVertices, GL_STATIC_DRAW);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    // glDepthMask(GL_FALSE);
    VernonOpenGLBackend.glDepthFunc(GL_LEQUAL); // change depth function so depth test passes when
                                                // values are equal to depth buffer's content
    shader.shaderBind();
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f new_view = camera->view();
    // remove translate vector
    new_view.col(3).setZero();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader.SetUniformLocation(new_view.data(), UniformType::Matrix4, 1, "view");
    shader.SetUniformLocation((void *)camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader.SetUniformLocation((void *)model.data(), UniformType::Matrix4, 1, "model");

    int cube_map_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&cube_map_sampler, UniformType::Sampler2D, 1, "cubeMap");
    // skybox cube
    VernonOpenGLBackend.glBindVertexArray(skyboxVAO);

    texture.bindTexture(GL_TEXTURE0);

    VernonOpenGLBackend.glDrawArrays(GL_TRIANGLES, 0, 36);
    VernonOpenGLBackend.glDepthFunc(GL_LESS);
    // glDepthMask(GL_TRUE);
    VernonOpenGLBackend.glDeleteBuffers(1, &skyboxVBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &skyboxVAO);
    shader.shaderRelease();
}

void CustomedRenderPass::render() { render_func(); }

} // namespace render
} // namespace vernon
