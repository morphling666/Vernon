#include "logger/logger.h"
#include "scene.h"
#include <memory>

namespace Vernon {

CLASS_REGISTER(Render::Sampler2D)

namespace Render {

Sampler2D::Sampler2D(const std::string &path) {
    tex_name = path;
    sampler = -1;
    texture.createTexture(path, GL_RGB, GL_UNSIGNED_BYTE);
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

void RenderPass::attachShader(const std::string &vert, const std::string &frag) { shader.shaderInit(vert, frag); }

void RenderPass::allocateVertexBuffer(int vertex_size, int size_per_vertex) {
    vertex_buffer.resize(vertex_size * size_per_vertex);
    vertex_num = vertex_size;
    num_per_vertex = size_per_vertex;
}

void RenderPass::allocateElementBuffer(int elem_size) { element_buffer.resize(elem_size); }

void RenderPass::commitToVertexBuffer(int slot_id, const UniformAttribute &attr) {
    vertex_buffer[slot_id * vertex_num] = 0;
}

void RenderPass::addAttribute(const UniformAttribute &attr) { uniform_attribute[attr.name] = attr; }

void RenderPass::deleteAttribute(const std::string &name) { uniform_attribute.erase(name); }

void RenderPass::commitToElementBuffer(int slot_id, int value) { element_buffer[slot_id] = value; }

void RenderPass::render(Scene *scene) {}

void RenderPass::resourceRelease() {}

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
    Camera *camera = scene->getCamera();
    shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->model.data(), MATRIX4x4, 1, "model");
    shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");
    Eigen::Vector3f color(0.3, 0.3, 0.3);
    shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");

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
    shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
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

CubeMapEnvironmentPass::CubeMapEnvironmentPass(const std::string_view &name, const std::vector<std::string> &paths)
    : RenderPass(name) {
    std::string vert = vernon_base_dir + "shaders/cube_map.vert";
    std::string frag = vernon_base_dir + "shaders/cube_map.frag";
    shader.shaderInit(vert, frag);
    texture.createTexture(paths);
    texture.loadCubeMapPixels(paths, env_wh, env_pixels);
    prt.init(env_wh.first, env_wh.second);
    light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::setCubeMap(const std::vector<std::string> &paths) {
    texture.createTexture(paths);
    texture.loadCubeMapPixels(paths, env_wh, env_pixels);
    prt.init(env_wh.first, env_wh.second);
    light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::render(Scene *scene) {
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    GLuint skyboxVAO, skyboxVBO;
    glGenVertexArrays(1, &skyboxVAO);
    glGenBuffers(1, &skyboxVBO);
    glBindVertexArray(skyboxVAO);
    glBindBuffer(GL_ARRAY_BUFFER, skyboxVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(skyboxVertices), &skyboxVertices, GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    // glDepthMask(GL_FALSE);
    glDepthFunc(GL_LEQUAL); // change depth function so depth test passes when
                            // values are equal to depth buffer's content
    shader.shaderBind();
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f new_view = camera->view;
    // remove translate vector
    new_view.col(3).setZero();
    shader.SetUniformLocation(new_view.data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(camera->model.data(), MATRIX4x4, 1, "model");
    shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");

    int cube_map_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&cube_map_sampler, SCALAR_INT, 1, "cubeMap");
    // skybox cube
    glBindVertexArray(skyboxVAO);

    texture.bindTexture(GL_TEXTURE0);

    glDrawArrays(GL_TRIANGLES, 0, 36);
    glDepthFunc(GL_LESS);
    // glDepthMask(GL_TRUE);
    glDeleteBuffers(1, &skyboxVBO);
    glDeleteVertexArrays(1, &skyboxVAO);
    shader.shaderRelease();
}

CascadedShadowMapPass::CascadedShadowMapPass(const std::string_view &name, int width, int height, int slice)
    : RenderPass(name), resolution_width(width), resolution_height(height), cascaded_slice(slice),
      shadow_texture(slice) {

    std::string vert = vernon_base_dir + "shaders/shadow_map.vert";
    std::string frag = vernon_base_dir + "shaders/shadow_map.frag";
    shader.shaderInit(vert, frag);

    glGenFramebuffers(1, &shadowmap_framebuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowmap_framebuffer);
    GLuint shadow_map_id;
    glGenTextures(1, &shadow_map_id);
    glBindTexture(GL_TEXTURE_2D, shadow_map_id);

    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, resolution_width, resolution_height, 0, GL_RGBA, GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, shadow_map_id, 0);
    GLuint attachments[1] = {GL_COLOR_ATTACHMENT0};
    glDrawBuffers(1, attachments);
    GLuint rboDepth;
    glGenRenderbuffers(1, &rboDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, resolution_width, resolution_height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rboDepth);

    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cout << "shadow map framebuffer not complete!" << std::endl;
        glDeleteTextures(1, &shadow_map_id);
        glDeleteRenderbuffers(1, &rboDepth);
        glDeleteBuffers(1, attachments);
        glDeleteFramebuffers(1, &shadowmap_framebuffer);
        return;
    }
    shadow_texture[0] = shadow_map_id;
}

void CascadedShadowMapPass::render(Scene *scene) {
    shader.shaderBind();
    glViewport(0, 0, resolution_width, resolution_height);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowmap_framebuffer);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
    Utils::BoundBox3f aabb_orig = scene->getBoundBox();
    for (auto it = lights.begin(); it != lights.end(); ++it) {
        Eigen::Matrix4f &lightVP = it->second->calcLightVPMatrix(aabb_orig.minVertex, aabb_orig.maxVertex);
        for (auto &obj : scene->getObjects()) {
            if (obj.second->trait != Geometry::VOXEL_MESH) {
                Eigen::Matrix4f obj_model = Eigen::Matrix4f::Identity();
                Eigen::Matrix4f lightMVP = lightVP * obj_model;
                shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second)->setShadowMap(lightMVP, shadow_texture[0]);
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second)->renderShadowMap();
            }
        }
    }
    shader.shaderRelease();
    // restore framebuffer
    glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
    glBindFramebuffer(GL_FRAMEBUFFER, scene->getWindow()->defaultFramebufferObject());
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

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

    glViewport(0, 0, resolution_width, resolution_height);
    glBindFramebuffer(GL_FRAMEBUFFER, gbuffer_framebuffer);

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    Camera *camera = scene->getCamera();
    int shadowmap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadowmap_sampler, SCALAR_INT, 1, "shadowMap");
    shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

    int diffusemap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&diffusemap_sampler, SCALAR_INT, 1, "Kd");

    int normalmap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normalmap_sampler, SCALAR_INT, 1, "Nt");
    std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
    Utils::BoundBox3f aabb_orig = scene->getBoundBox();
    for (auto it = lights.begin(); it != lights.end(); ++it) {
        Eigen::Matrix4f &lightVP = it->second->calcLightVPMatrix(aabb_orig.minVertex, aabb_orig.maxVertex);
        shader.SetUniformLocation(it->second->position.data(), VECTOR3, 1, "lightPos");
        if (it->second->type == DIRECTIONAL_LIGHT) {
            shader.SetUniformLocation(dynamic_cast<DirectionalLight *>(it->second.get())->direction.data(), VECTOR3, 1,
                                      "lightDir");
        }
        shader.SetUniformLocation(&it->second->type, SCALAR_INT, 1, "lightType");
        for (auto &obj : scene->getObjects()) {
            if (obj.second->trait != Geometry::VOXEL_MESH) {
                Eigen::Matrix4f obj_model = Eigen::Matrix4f::Identity();
                shader.SetUniformLocation(obj_model.data(), MATRIX4x4, 1, "model");
                Eigen::Matrix4f lightMVP = lightVP * obj_model;
                shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
                // obj.second->setShadowMap(lightMVP, shadow_texture);
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second)->renderGBuffers();
            }
        }
    }
    shader.shaderRelease();
    // restore framebuffer
    glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
    glBindFramebuffer(GL_FRAMEBUFFER, scene->getWindow()->defaultFramebufferObject());
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

ForwardRenderPass::ForwardRenderPass(const std::string_view &name) : RenderPass(name) {}

ForwardRenderPass::ForwardRenderPass(const std::string_view &name, GBuffer &buffer)
    : RenderPass(name), gbuffer(buffer) {}

void ForwardRenderPass::render(Scene *scene) {
    bool enableGlobalIllumination = false;
    Camera *camera = scene->getCamera();
    // std::map<float, std::shared_ptr<Geometry::Object>> sorted_objects;
    // for (auto &obj : scene->getObjects()) {
    //     if (obj.second->isTransparent()) {
    //         // make depthest transparetn object sort in the front
    //         Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(obj.second->centroid);
    //         sorted_objects.insert({1.0 - ndc_pos.z(), obj.second});
    //     } else {
    //         // make opaque object sort in the front, index promise to less than -1
    //         sorted_objects.insert({-(obj.first + 2), obj.second});
    //     }
    // }
    // for (auto it = sorted_objects.begin(); it != sorted_objects.end(); ++it) {
    //     if (std::dynamic_pointer_cast<Geometry::PolygonMesh>(it->second)) {
    //         if (enableGlobalIllumination) {
    //             std::dynamic_pointer_cast<Geometry::PolygonMesh>(it->second)->setGBuffer(gbuffer);
    //             std::dynamic_pointer_cast<Geometry::PolygonMesh>(it->second)->enableGlobalIllumination();
    //         } else
    //             std::dynamic_pointer_cast<Geometry::PolygonMesh>(it->second)->disableGlobalIllumination();
    //         VernonLogging.getLogger("render").VWarning("render_mode={}",scene->getRenderMode());
    //         std::dynamic_pointer_cast<Geometry::PolygonMesh>(it->second)->render(scene->getRenderMode());
    //     }
    // }
    auto &objects = scene->getObjects();
    std::map<float, int> sorted_objects;
    for (auto &obj : scene->getObjects()) {
        if (obj.second->isTransparent()) {
            // make depthest transparetn object sort in the front
            Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(obj.second->centroid);
            sorted_objects.insert({1.0 - ndc_pos.z(), obj.first});
        } else {
            // make opaque object sort in the front, index promise to less than -1
            sorted_objects.insert({-(obj.first + 2), obj.first});
        }
    }
    for (auto it = sorted_objects.begin(); it != sorted_objects.end(); ++it) {
        if (std::dynamic_pointer_cast<Geometry::PolygonMesh>(objects[it->second])) {
            if (enableGlobalIllumination) {
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(objects[it->second])->setGBuffer(gbuffer);
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(objects[it->second])->enableGlobalIllumination();
            } else
                std::dynamic_pointer_cast<Geometry::PolygonMesh>(objects[it->second])->disableGlobalIllumination();
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(objects[it->second])->render(scene->getRenderMode());
        }
    }
}

void CustomedRenderPass::render(Scene *scene) { render_func(); }

DeferredRenderPass::DeferredRenderPass(const std::string_view &name) : RenderPass(name) {}

void DeferredRenderPass::render(Scene *scene) {}

} // namespace Render
} // namespace Vernon
