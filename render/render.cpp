#include "render.h"
#include "texture.h"

namespace Vernon {

CLASS_REGISTER(Sampler2D)

Sampler2D::Sampler2D(const std::string &path) {
    tex_name = path;
    sampler = -1;
    Texture tex;
    tex_id = tex.loadTexture(path);
    std::cout << "tex id = " << tex_id << std::endl;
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

RenderPass::RenderPass() {}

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

void RenderPass::commitToElementBuffer(int slot_id, int value) {
    VERNON_ASSERT(slot_id >= 0 && slot_id < static_cast<int>(element_buffer.size()), "element buffer overflow");
    element_buffer[slot_id] = value;
}

void RenderPass::render(int primitive_type) {
    shader.shaderBind();
    // send uniform value
    for (auto it = uniform_attribute.begin(); it != uniform_attribute.end(); ++it) {
        shader.SetUniformLocation(it->second.ptr, it->second.type, it->second.count, it->first);
    }
    // send vertex buffer and active vertex attribute
    GLuint VAO, VBO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat), vertex_buffer.data(), GL_STATIC_DRAW);
    for (int i = 0; i < vertex_attribute.size(); ++i) {
        glVertexAttribPointer(i, vertex_attribute[i].size, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                              (void *)vertex_attribute[i].offset);
        glEnableVertexAttribArray(i);
    }
    // send primitives element index buffer
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    // draw call
    glDrawElements(primitive_type, element_buffer.size(), GL_UNSIGNED_INT, 0);
    // release objects
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);

    shader.shaderRelease();
}

void RenderPass::resourceRelease() {}

EnvironmentPass::EnvironmentPass() {}

void EnvironmentPass::render(int primitive_type) {
    //    shader.shaderBind();

    //    shader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1, "projection");
    //    shader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1, "model");
    //    shader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    //    unsigned int VBO, VAO;
    //    glGenVertexArrays(1, &VAO);
    //    glGenBuffers(1, &VBO);
    //    glBindVertexArray(VAO);
    //    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    //    GLfloat lines[12] = {0.0f};
    //    for (float z = -100.0f; z < 101.0f; z += 1.0f) {
    //        lines[0] = -100.0f;
    //        lines[2] = z;
    //        lines[3] = 100.0f;
    //        lines[5] = z;
    //        lines[6] = z;
    //        lines[8] = -100.0f;
    //        lines[9] = z;
    //        lines[11] = 100.0f;
    //        glBufferData(GL_ARRAY_BUFFER, sizeof(lines), lines, GL_STATIC_DRAW);
    //        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    //        glEnableVertexAttribArray(0);
    //        glDrawArrays(GL_LINES, 0, 4);
    //    }
    //    glDeleteVertexArrays(1, &VAO);
    //    glDeleteBuffers(1, &VBO);
    //    shader.shaderRelease();
}

CubeMapEnvironmentPass::CubeMapEnvironmentPass() {}

void CubeMapEnvironmentPass::setCubeMap(const std::vector<std::string> &paths) {
    //    Texture texture;
    //    envTextureId = texture.loadCubeMapTexture(faces);
    //    std::cout << "env id=" << envTextureId << std::endl;
    //    texture.loadCubeMapPixels(paths, env_pixels);
    //    env_wh = texture.getCubeMapWH(faces);
    //    prt.init(env_wh.first, env_wh.second);
    //    light_coeff = prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
}

void CubeMapEnvironmentPass::render(int primitive_type) {
    //    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    //    GLuint skyboxVAO, skyboxVBO;
    //    glGenVertexArrays(1, &skyboxVAO);
    //    glGenBuffers(1, &skyboxVBO);
    //    glBindVertexArray(skyboxVAO);
    //    glBindBuffer(GL_ARRAY_BUFFER, skyboxVBO);
    //    glBufferData(GL_ARRAY_BUFFER, sizeof(skyboxVertices), &skyboxVertices, GL_STATIC_DRAW);
    //    glEnableVertexAttribArray(0);
    //    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    //    // glDepthMask(GL_FALSE);
    //    glDepthFunc(GL_LEQUAL); // change depth function so depth test passes when
    //                            // values are equal to depth buffer's content
    //    shader.shaderBind();
    //    glm::mat4x4 new_view = glm::mat4x4(glm::mat3(view));
    //    shader.SetUniformLocation(glm::value_ptr(new_view), MATRIX4x4, 1, "view");

    //    shader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1, "model");
    //    shader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1, "projection");

    //    int cube_map_sampler = shader.allocateSamplerID();
    //    shader.SetUniformLocation(&cube_map_sampler, SCALE_INT, 1, "cubeMap");
    //    // skybox cube
    //    glBindVertexArray(skyboxVAO);

    //    Texture texture;
    //    texture.bindTexture(GL_TEXTURE0, GL_TEXTURE_CUBE_MAP, envTextureId);
    //    glDrawArrays(GL_TRIANGLES, 0, 36);
    //    glDepthFunc(GL_LESS);
    //    // glDepthMask(GL_TRUE);
    //    glDeleteBuffers(1, &skyboxVBO);
    //    glDeleteVertexArrays(1, &skyboxVAO);
    //    shader.shaderRelease();
}

CascadedShadowMapPass::CascadedShadowMapPass(int slice) : cascaded_slice(slice) {
    //    resolution_width = 2048;
    //    resolution_height = 2048;

    //    glGenFramebuffers(1, &shadowMapFrameBuffer);
    //    glBindFramebuffer(GL_FRAMEBUFFER, shadowMapFrameBuffer);

    //    glGenTextures(1, &shadow_map_id);
    //    glBindTexture(GL_TEXTURE_2D, shadow_map_id);

    //    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, resolution_width, resolution_height, 0, GL_RGBA, GL_FLOAT, 0);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    //    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    //    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, shadow_map_id, 0);
    //    GLuint attachments[1] = {GL_COLOR_ATTACHMENT0};
    //    glDrawBuffers(1, attachments);
    //    GLuint rboDepth;
    //    glGenRenderbuffers(1, &rboDepth);
    //    glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
    //    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, resolution_width, resolution_height);
    //    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, rboDepth);

    //    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    //        std::cout << "shadow map framebuffer not complete!" << std::endl;
    //        glDeleteTextures(1, &shadow_map_id);
    //        glDeleteRenderbuffers(1, &rboDepth);
    //        glDeleteBuffers(1, attachments);
    //        glDeleteFramebuffers(1, &shadowMapFrameBuffer);
    //        return;
    //    }
}

void CascadedShadowMapPass::render(int primitive_type) {
    //    shader.shaderBind();
    //    glViewport(0, 0, resolution_width, resolution_height);
    //    glBindFramebuffer(GL_FRAMEBUFFER, shadowMapFrameBuffer);
    //    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    //    vector<mat4> lightVPs(lights.size());
    //    for (size_t i = 0; i < lights.size(); ++i) {
    //        lightVPs[i] = lights[i]->getLightVPMatrix(aabb_orig.minVertex, aabb_orig.maxVertex);
    //        for (auto &obj : objects) {
    //            if (obj.second->trait != VOXEL_MESH) {
    //                glm::mat4 obj_model = dynamic_pointer_cast<PolygonMesh>(obj.second)->getModel();
    //                glm::mat4 lightMVP = lightVPs[i] * obj_model;
    //                shader.SetUniformLocation(glm::value_ptr(lightMVP), MATRIX4x4, 1, "lightMVP");
    //                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderShadowMap();
    //            }
    //        }
    //    }
    //    shader.shaderRelease();
}

GBufferPass::GBufferPass() {
    //    GLuint gbufferFrameBuffer;
    //    GBufferStatus status =
    //        buffer.prepareGBufferTexture(gbufferFrameBuffer, resolution_width, resolution_height);

    //    if (status != GBufferSuccess) {
    //        std::cout << "prepare Gbuffer failed!" << std::endl;
    //        glDeleteTextures(1, &shadowTexture);
    //        glDeleteRenderbuffers(1, &rboDepth);
    //        glDeleteBuffers(1, attachments);
    //        glDeleteFramebuffers(1, &shadowMapFrameBuffer);
    //        buffer.release();
    //        return;
    //    }
}

void GBufferPass::render(int primitive_type) {
    //    shader.shaderBind();

    //    glViewport(0, 0, 2 * current_window->width(), 2 * current_window->height());
    //    glBindFramebuffer(GL_FRAMEBUFFER, gbufferFrameBuffer);

    //    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    //    int shadowMap = 0;
    //    shader.SetUniformLocation(&shadowMap, SCALE_INT, 1, "shadowMap");
    //    shader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1, "projection");
    //    shader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    //    int Kd = 1;
    //    shader.SetUniformLocation(&Kd, SCALE_INT, 1, "Kd");
    //    int Nt = 2;
    //    shader.SetUniformLocation(&Nt, SCALE_INT, 1, "Nt");
    //    for (size_t i = 0; i < lights.size(); ++i) {
    //        shader.SetUniformLocation(lights[i]->position.data(), VECTOR3, 1, "lightPos");
    //        if (lights[i]->type == DIRECTIONAL_LIGHT) {
    //            shader.SetUniformLocation(dynamic_cast<DirectionalLight *>(lights[i].get())->direction.data(),
    //                                             VECTOR3, 1, "lightDir");
    //        }
    //        shader.SetUniformLocation(&(lights[i]->type), SCALE_INT, 1, "lightType");
    //        for (auto &obj : objects) {
    //            if (obj.second->trait != VOXEL_MESH) {
    //                glm::mat obj_model = dynamic_pointer_cast<PolygonMesh>(obj.second)->getModel();
    //                gbufferShader.SetUniformLocation(glm::value_ptr(obj_model), MATRIX4x4, 1, "model");
    //                mat4x4 lightMVP = lightVPs[i] * obj_model;
    //                shader.SetUniformLocation(glm::value_ptr(lightMVP), MATRIX4x4, 1, "lightMVP");
    //                obj.second->setShadowMap(lightMVP, shadowTexture);
    //                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderGBuffers();
    //            }
    //        }
    //    }
    //    shader.shaderRelease();
}

MeshFaceRenderPass::MeshFaceRenderPass() {}

void MeshFaceRenderPass::render(int primitive_type) {
    //    for (auto mg = mesh_group.begin(); mg != mesh_group.end(); ++mg) {
    //        Shader &shader = mg->second.material->shader;
    //        shader.shaderBind();
    //        shader.SetUniformLocation(glm::value_ptr(lightMVP), MATRIX4x4, 1, "depthMVP");
    //        int shadowMap = shader.allocateSamplerID();
    //        shader.SetUniformLocation(&shadowMap, SAMPLER2D, 1, "shadowMap");

    //        Texture tex;
    //        tex.bindTexture(GL_TEXTURE0 + shadowMap, GL_TEXTURE_2D, shadowMapTexture);

    //        glm::mat4x4 projection = viewers->getProjection();
    //        glm::mat4x4 view = viewers->getView();
    //        shader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1, "projection");
    //        shader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1, "model");
    //        shader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    //        shader.SetUniformLocation(camera.position.data(), VECTOR3, 1, "cameraPos");
    //        shader.SetUniformLocation(light->position.data(), VECTOR3, 1, "lightPos");
    //        if (light->type == DIRECTIONAL_LIGHT) {
    //            DirectionalLight *dl = dynamic_cast<DirectionalLight *>(light.get());
    //            shader.SetUniformLocation(dl->direction.data(), VECTOR3, 1, "lightDir");
    //            shader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1, "lightRadiance");
    //        } else if (light->type == POINT_LIGHT) {
    //            PointLight *pl = dynamic_cast<PointLight *>(light.get());
    //            shader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1, "intensity");
    //            shader.SetUniformLocation(&pl->constant, SCALE_FLOAT, 1, "constant");
    //            shader.SetUniformLocation(&pl->linear, SCALE_FLOAT, 1, "linear");
    //            shader.SetUniformLocation(&pl->quadratic, SCALE_FLOAT, 1, "quadratic");
    //        } else if (light->type == SPOT_LIGHT) {
    //            SpotLight *sl = dynamic_cast<SpotLight *>(light.get());
    //            shader.SetUniformLocation(sl->position.data(), VECTOR3, 1, "lightPos");
    //            shader.SetUniformLocation(sl->direction.data(), VECTOR3, 1, "lightDir");
    //            shader.SetUniformLocation(sl->intensity.data(), VECTOR3, 1, "intensity");
    //            shader.SetUniformLocation(&sl->cutoff, SCALE_FLOAT, 1, "cutoff");
    //            shader.SetUniformLocation(&sl->outer_cutoff, SCALE_FLOAT, 1, "outer_cutoff");
    //            shader.SetUniformLocation(&sl->constant, SCALE_FLOAT, 1, "constant");
    //            shader.SetUniformLocation(&sl->linear, SCALE_FLOAT, 1, "linear");
    //            shader.SetUniformLocation(&sl->quadratic, SCALE_FLOAT, 1, "quadratic");
    //        }
    //        shader.SetUniformLocation(&(light->type), SCALE_INT, 1, "lightType");
    //        prepareForRender();
    //        shader.SetUniformLocation(&mg->second.material->type, SCALE_INT, 1, "material_type");
    //        mg->second.material->loadUniformData();

    //        GLuint EBO;
    //        glGenBuffers(1, &EBO);
    //        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    //        glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer[mg->first].size() * sizeof(int),
    //                     triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
    //        glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT, 0);

    //        glDeleteBuffers(1, &EBO);
    //        glDeleteVertexArrays(1, &VAO);
    //        glDeleteBuffers(1, &VBO);

    //        shader.shaderRelease();
    //    }
}

ForwardRenderPass::ForwardRenderPass() {}

void ForwardRenderPass::render(int primitive_type) {
    //    glViewport(0, 0, resolution_width, resolution_height);
    //    glBindFramebuffer(GL_FRAMEBUFFER, qt_buffer);

    //    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    //    sub_graph.render();
    //    for (auto &obj : objects) {
    //        if (obj.second->trait != VOXEL_MESH) {
    //            dynamic_pointer_cast<PolygonMesh>(obj.second)->setGBuffer(buffer);
    //            if (enableGlobalIllumination)
    //                dynamic_pointer_cast<PolygonMesh>(obj.second)->enableGlobalIllumination();
    //            else
    //                dynamic_pointer_cast<PolygonMesh>(obj.second)->disableGlobalIllumination();
    //            dynamic_pointer_cast<PolygonMesh>(obj.second)->render(renderMode);
    //            int obj_idx = object_to_index[obj.second];
    //            int group_id = object_to_group[obj_idx];
    //            if (selected_groups.find(group_id) != selected_groups.end())
    //                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderSilhouette();
    //        }
    //    }
}

DeferredRenderPass::DeferredRenderPass() {}

void DeferredRenderPass::render(int primitive_type) {}

RenderGraph::RenderGraph() {}

void RenderGraph::setFixedThreadNumber(int thread_num) {}

void RenderGraph::build_pass(RenderPass *pass) {}

void RenderGraph::render() {}

} // namespace Vernon
