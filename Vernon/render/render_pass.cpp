#include "logger/logger.h"
#include "scene/assets.h"
#include <memory>

namespace Vernon {

CLASS_REGISTER(Render::Sampler2D)

namespace Render {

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

RenderPass::RenderPass(const std::string_view &name) : pass_name(name) {}

void RenderPass::render(Scene *scene) {}

EnvironmentPass::EnvironmentPass(const std::string_view &name) : RenderPass(name) {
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

void EnvironmentPass::render(Scene *scene) {
    shader.shaderBind();
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
    shader.SetUniformLocation((void *)camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation((void *)model.data(), MATRIX4x4, 1, "model");
    shader.SetUniformLocation((void *)camera->view().data(), MATRIX4x4, 1, "view");
    Eigen::Vector3f color(0.3, 0.3, 0.3);
    shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");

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
    shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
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

CubeMapEnvironmentPass::CubeMapEnvironmentPass(const std::string_view &name, const std::array<std::string, 6> &paths)
    : RenderPass(name) {
    shader = assets_manager.getShaderByName("CubeMap");
    texture.createTexture(paths);
    texture.loadCubeMapPixels(paths, env_wh, env_pixels);
    prt.init(env_wh.first, env_wh.second);
    light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::setCubeMap(const std::array<std::string, 6> &paths) {
    texture.createTexture(paths);
    texture.loadCubeMapPixels(paths, env_wh, env_pixels);
    prt.init(env_wh.first, env_wh.second);
    light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::render(Scene *scene) {
    VernonOpenGLBackend.glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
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
    shader.SetUniformLocation(new_view.data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation((void *)camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation((void *)model.data(), MATRIX4x4, 1, "model");

    int cube_map_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&cube_map_sampler, SCALAR_INT, 1, "cubeMap");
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

// CascadedShadowMapPass::CascadedShadowMapPass(const std::string_view &name, int width, int height, int slice)
//     : RenderPass(name), resolution_width(width), resolution_height(height), cascaded_slice(slice),
//       shadow_texture(slice) {

//     std::string vert = vernon_base_dir + "shaders/shadow_map.vert";
//     std::string frag = vernon_base_dir + "shaders/shadow_map.frag";
//     shader.shaderInit(vert, frag);

//     VernonOpenGLBackend.glGenFramebuffers(1, &shadowmap_framebuffer);
//     VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, shadowmap_framebuffer);
//     GLuint shadow_map_id;
//     VernonOpenGLBackend.glGenTextures(1, &shadow_map_id);
//     VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, shadow_map_id);

//     VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, resolution_width, resolution_height, 0, GL_RGBA,
//                                      GL_FLOAT, 0);
//     VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
//     VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
//     VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
//     VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
//     VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, shadow_map_id, 0);
//     GLuint attachments[1] = {GL_COLOR_ATTACHMENT0};
//     VernonOpenGLBackend.glDrawBuffers(1, attachments);
//     GLuint rboDepth;
//     VernonOpenGLBackend.glGenRenderbuffers(1, &rboDepth);
//     VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
//     VernonOpenGLBackend.glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, resolution_width,
//     resolution_height); VernonOpenGLBackend.glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
//     GL_RENDERBUFFER, rboDepth);

//     if (VernonOpenGLBackend.glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
//         std::cout << "shadow map framebuffer not complete!" << std::endl;
//         VernonOpenGLBackend.glDeleteTextures(1, &shadow_map_id);
//         VernonOpenGLBackend.glDeleteRenderbuffers(1, &rboDepth);
//         VernonOpenGLBackend.glDeleteBuffers(1, attachments);
//         VernonOpenGLBackend.glDeleteFramebuffers(1, &shadowmap_framebuffer);
//         return;
//     }
//     shadow_texture[0] = shadow_map_id;
// }

// void CascadedShadowMapPass::render(Scene *scene) {
//     shader.shaderBind();
//     VernonOpenGLBackend.glViewport(0, 0, resolution_width, resolution_height);
//     VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, shadowmap_framebuffer);
//     VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
//     std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
//     Geometry::BoundBox3f aabb_orig = scene->getBoundBox();
//     for (auto it = lights.begin(); it != lights.end(); ++it) {
//         Eigen::Matrix4f &lightVP = it->second->calcLightVPMatrix(aabb_orig.minVertex(), aabb_orig.maxVertex());
//         for (auto &obj : scene->getObjects()) {
//             if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second->shape())) {
//                 Eigen::Matrix4f obj_model = Eigen::Matrix4f::Identity();
//                 Eigen::Matrix4f lightMVP = lightVP * obj_model;
//                 shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
//                 mesh->setShadowMap(lightMVP, shadow_texture[0]);
//                 mesh->renderShadowMap();
//             }
//         }
//     }
//     shader.shaderRelease();
//     // restore framebuffer
//     VernonOpenGLBackend.glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
//     VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, scene->framebuffer().framebufferId());
//     VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
// }

GBufferPass::GBufferPass(const std::string_view &name, GLuint shadow_tex)
    : RenderPass(name), shadow_texture(shadow_tex) {
    resolution_width = -1;
    resolution_height = -1;
    std::string vert = vernon_base_dir + "shaders/gbuffer.vert";
    std::string frag = vernon_base_dir + "shaders/gbuffer.frag";
    shader.shaderInit(vert, frag);
    GBufferStatus status = gbuffer.prepareGBufferTexture(gbuffer_framebuffer, resolution_width, resolution_height);

    if (status != GBufferSuccess) {
        std::cout << "prepare Gbuffer failed!" << std::endl;
        // glDeleteTextures(1, &shadow_texture);
        // glDeleteRenderbuffers(1, &rboDepth);
        // glDeleteBuffers(1, attachments);
        // glDeleteFramebuffers(1, &shadowMapFrameBuffer);
        gbuffer.release();
        return;
    }
}

GBufferPass::GBufferPass(const std::string_view &name, int width, int height, GLuint shadow_tex)
    : RenderPass(name), resolution_width(width), resolution_height(height), shadow_texture(shadow_tex) {
    std::string vert = vernon_base_dir + "shaders/gbuffer.vert";
    std::string frag = vernon_base_dir + "shaders/gbuffer.frag";
    shader.shaderInit(vert, frag);
    GBufferStatus status = gbuffer.prepareGBufferTexture(gbuffer_framebuffer, resolution_width, resolution_height);

    if (status != GBufferSuccess) {
        std::cout << "prepare Gbuffer failed!" << std::endl;
        // glDeleteTextures(1, &shadow_texture);
        // glDeleteRenderbuffers(1, &rboDepth);
        // glDeleteBuffers(1, attachments);
        // glDeleteFramebuffers(1, &shadowMapFrameBuffer);
        gbuffer.release();
        return;
    }
}

void GBufferPass::render(Scene *scene) {
    if (!resolution_width)
        resolution_width = 2 * scene->width();
    if (!resolution_height)
        resolution_height = 2 * scene->height();
    shader.shaderBind();

    VernonOpenGLBackend.glViewport(0, 0, resolution_width, resolution_height);
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, gbuffer_framebuffer);

    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    int shadowmap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadowmap_sampler, SCALAR_INT, 1, "shadowMap");
    shader.SetUniformLocation((void *)camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation((void *)camera->view().data(), MATRIX4x4, 1, "view");

    int diffusemap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&diffusemap_sampler, SCALAR_INT, 1, "Kd");

    int normalmap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normalmap_sampler, SCALAR_INT, 1, "Nt");
    // std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
    Geometry::BoundBox3f aabb_orig = scene->getBoundBox();
    for (auto &light : scene->getLights()) {
        Eigen::Matrix4f lightVP = light->calcLightVPMatrix(aabb_orig, resolution_width, resolution_height);
        LightType light_type = light->type();
        shader.SetUniformLocation(&light_type, SCALAR_INT, 1, "lightType");
        if (auto dir_light = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            shader.SetUniformLocation((void *)dir_light->direction().data(), VECTOR3, 1, "lightDir");
        } else if (auto plight = std::dynamic_pointer_cast<PointLight>(light)) {
            shader.SetUniformLocation((void *)plight->position().data(), VECTOR3, 1, "lightPos");
        }
        for (auto &obj : scene->getObjects()) {
            for (auto &child : obj->children()) {
                if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(child)) {
                    Eigen::Matrix4f obj_model = Eigen::Matrix4f::Identity();
                    shader.SetUniformLocation(obj_model.data(), MATRIX4x4, 1, "model");
                    Eigen::Matrix4f lightMVP = lightVP * obj_model;
                    shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
                    mesh->renderGBuffers();
                }
            }
        }
    }
    shader.shaderRelease();
    // restore framebuffer
    VernonOpenGLBackend.glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
    VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, scene->framebuffer().framebufferId());
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

ForwardRenderPass::ForwardRenderPass(const std::string_view &name) : RenderPass(name) {}

ForwardRenderPass::ForwardRenderPass(const std::string_view &name, GBuffer &buffer)
    : RenderPass(name), gbuffer(buffer) {}

void ForwardRenderPass::setRenderMode(Scene *scene, int mode) {
    // for (auto &obj : scene->getObjects()) {
    //     if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second->shape())) {
    //         mesh->render_pass->setRenderMode(mode);
    //     }
    // }
}

void ForwardRenderPass::setGI(bool enable_gi) { enableGlobalIllumination = enable_gi; }

void ForwardRenderPass::render(Scene *scene) {
    bool enableGlobalIllumination = false;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    auto &objects = scene->getObjects();
    std::map<float, int> sorted_objects;
    for (auto &obj : scene->getObjects()) {
        ObjectId id = scene->getObjectId(obj->name()).value();
        for (auto &child : obj->children()) {
            if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(child)) {
                if (mesh->isTransparent()) {
                    // make depthest transparetn object sort in the front
                    Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(mesh->centroid());
                    sorted_objects.insert({1.0 - ndc_pos.z(), id});
                } else {
                    // make opaque object sort in the front, index promise to less than -1
                    sorted_objects.insert({-(2.0 + id), id});
                }
            }
        }
    }
    for (auto it = sorted_objects.begin(); it != sorted_objects.end(); ++it) {
        auto obj = objects.getItem(it->second);
        for (auto &child : obj->children()) {
            if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(child)) {
                if (enableGlobalIllumination) {
                    mesh->setGBuffer(gbuffer);
                    mesh->enableGlobalIllumination();
                } else
                    mesh->disableGlobalIllumination();
                mesh->render(scene);
            }
        }
    }
}

void CustomedRenderPass::render(Scene *scene) { render_func(scene); }

DeferredRenderPass::DeferredRenderPass(const std::string_view &name) : RenderPass(name) {}

void DeferredRenderPass::render(Scene *scene) {}

} // namespace Render
} // namespace Vernon
