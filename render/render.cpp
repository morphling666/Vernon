//#include "render.h"
//#include "texture.h"
#include "Scene.h"

namespace Vernon {

CLASS_REGISTER(Sampler2D)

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

RenderPass::RenderPass(Scene *scene_) : scene(scene_) {}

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

EnvironmentPass::EnvironmentPass(Scene *scene_) : RenderPass(scene_) {
    string vert = vernon_base_dir + "shaders/scene.vert";
    string frag = vernon_base_dir + "shaders/scene.frag";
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

void EnvironmentPass::render(int primitive_type) {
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

CubeMapEnvironmentPass::CubeMapEnvironmentPass(const std::vector<std::string> &paths, Scene *scene_)
    : RenderPass(scene_) {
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

void CubeMapEnvironmentPass::render(int primitive_type) {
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
    VernonMatrix4 new_view = camera->view;
    // remove translate vector
    new_view.col(3).setZero();
    shader.SetUniformLocation(new_view.data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(camera->model.data(), MATRIX4x4, 1, "model");
    shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");

    int cube_map_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&cube_map_sampler, SCALE_INT, 1, "cubeMap");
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

CascadedShadowMapPass::CascadedShadowMapPass(int width, int height, Scene *scene_, int slice)
    : RenderPass(scene_), resolution_width(width), resolution_height(height), cascaded_slice(slice),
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

void CascadedShadowMapPass::render(int primitive_type) {
    shader.shaderBind();
    glViewport(0, 0, resolution_width, resolution_height);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowmap_framebuffer);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
    BoundBox aabb_orig = scene->getBoundBox();
    for (auto it = lights.begin(); it != lights.end(); ++it) {
        Eigen::Matrix4f &lightVP = it->second->calcLightVPMatrix(aabb_orig.minVertex, aabb_orig.maxVertex);
        for (auto &obj : scene->getObjects()) {
            if (obj.second->trait != VOXEL_MESH) {
                Eigen::Matrix4f obj_model = obj.second->transform.getModelMatrix();
                Eigen::Matrix4f lightMVP = lightVP * obj_model;
                shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
                dynamic_pointer_cast<PolygonMesh>(obj.second)->setShadowMap(lightMVP, shadow_texture[0]);
                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderShadowMap();
            }
        }
    }
    shader.shaderRelease();
    // restore framebuffer
    glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
    glBindFramebuffer(GL_FRAMEBUFFER, scene->getWindow()->defaultFramebufferObject());
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

GBufferPass::GBufferPass(GLuint shadow_tex, Scene *scene_) : RenderPass(scene_), shadow_texture(shadow_tex) {
    resolution_width = 2 * scene->width();
    resolution_height = 2 * scene->height();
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

GBufferPass::GBufferPass(int width, int height, GLuint shadow_tex, Scene *scene_)
    : RenderPass(scene_), resolution_width(width), resolution_height(height), shadow_texture(shadow_tex) {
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

void GBufferPass::render(int primitive_type) {
    shader.shaderBind();

    glViewport(0, 0, resolution_width, resolution_height);
    glBindFramebuffer(GL_FRAMEBUFFER, gbuffer_framebuffer);

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    Camera *camera = scene->getCamera();
    int shadowmap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadowmap_sampler, SCALE_INT, 1, "shadowMap");
    shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

    int diffusemap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&diffusemap_sampler, SCALE_INT, 1, "Kd");

    int normalmap_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normalmap_sampler, SCALE_INT, 1, "Nt");
    std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
    BoundBox aabb_orig = scene->getBoundBox();
    for (auto it = lights.begin(); it != lights.end(); ++it) {
        Eigen::Matrix4f &lightVP = it->second->calcLightVPMatrix(aabb_orig.minVertex, aabb_orig.maxVertex);
        shader.SetUniformLocation(it->second->position.data(), VECTOR3, 1, "lightPos");
        if (it->second->type == DIRECTIONAL_LIGHT) {
            shader.SetUniformLocation(dynamic_cast<DirectionalLight *>(it->second.get())->direction.data(), VECTOR3, 1,
                                      "lightDir");
        }
        shader.SetUniformLocation(&it->second->type, SCALE_INT, 1, "lightType");
        for (auto &obj : scene->getObjects()) {
            if (obj.second->trait != VOXEL_MESH) {
                Eigen::Matrix4f obj_model = obj.second->transform.getModelMatrix();
                shader.SetUniformLocation(obj_model.data(), MATRIX4x4, 1, "model");
                Eigen::Matrix4f lightMVP = lightVP * obj_model;
                shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
                // obj.second->setShadowMap(lightMVP, shadow_texture);
                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderGBuffers();
            }
        }
    }
    shader.shaderRelease();
    // restore framebuffer
    glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
    glBindFramebuffer(GL_FRAMEBUFFER, scene->getWindow()->defaultFramebufferObject());
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

void MeshRenderPass::prepareRenderBuffer() {
    for (auto it = obj->getVertices().begin(); it != obj->getVertices().end(); ++it) {
        int i = it->first;
        // weight
        int joint_size = it->second->skin.joints.size();
        if (joint_size) {
            glm::vec4 s_pos =
                glm::vec4(it->second->position.x(), it->second->position.y(), it->second->position.z(), 1.0);
            glm::vec4 s_norm = glm::vec4(it->second->normal.x(), it->second->normal.y(), it->second->normal.z(), 1.0);
            glm::mat4 skinMatrix(0.0);
            for (int j = 0; j < joint_size; ++j) {
                skinMatrix += it->second->skin.weights[j] * it->second->skin.joints[j]->jointMatrix;
            }
            s_pos = skinMatrix * s_pos;
            // cout<<s_pos.x<<" "<<s_pos.y<<" "<<s_pos.z<<endl;
            // s_norm = skinMatrix * s_norm;
            render_buffer[i * 16] = s_pos.x;
            render_buffer[i * 16 + 1] = s_pos.y;
            render_buffer[i * 16 + 2] = s_pos.z;
            render_buffer[i * 16 + 3] = s_norm.x;
            render_buffer[i * 16 + 4] = s_norm.y;
            render_buffer[i * 16 + 5] = s_norm.z;
        }
    }
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, render_buffer.size() * sizeof(GLfloat), render_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)(8 * sizeof(float)));
    glEnableVertexAttribArray(3);
    // weight
    glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)(11 * sizeof(float)));
    glEnableVertexAttribArray(4);
    // joint size
    glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)(15 * sizeof(float)));
    glEnableVertexAttribArray(5);
}

MeshFaceRenderPass::MeshFaceRenderPass(PolygonMesh *obj_, GLuint shadow_id, Scene *scene_)
    : MeshRenderPass(obj_, scene_), shadow_texture(shadow_id) {}

void MeshFaceRenderPass::render(int primitive_type) {
    Camera *camera = scene->getCamera();
    for (auto &l : scene->getLight()) {
        std::unique_ptr<Light> &light = l.second;
        for (auto mg = obj->getMaterialGroup().begin(); mg != obj->getMaterialGroup().end(); ++mg) {
            Shader &shader = mg->second.material->shader;
            shader.shaderBind();
            VernonMatrix4 model = obj->transform.getModelMatrix();
            VernonMatrix4 lightMVP = model * light->getLightVPMatrix();
            shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
            int shadowMap = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadowMap, SAMPLER2D, 1, "shadowMap");

            Texture tex;
            tex.bindTexture(GL_TEXTURE0 + shadowMap, GL_TEXTURE_2D, shadow_texture);

            shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
            shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");
            shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

            shader.SetUniformLocation(camera->position.data(), VECTOR3, 1, "cameraPos");
            shader.SetUniformLocation(light->position.data(), VECTOR3, 1, "lightPos");
            if (light->type == DIRECTIONAL_LIGHT) {
                DirectionalLight *dl = dynamic_cast<DirectionalLight *>(light.get());
                shader.SetUniformLocation(dl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1, "lightRadiance");
            } else if (light->type == POINT_LIGHT) {
                PointLight *pl = dynamic_cast<PointLight *>(light.get());
                shader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&pl->constant, SCALE_FLOAT, 1, "constant");
                shader.SetUniformLocation(&pl->linear, SCALE_FLOAT, 1, "linear");
                shader.SetUniformLocation(&pl->quadratic, SCALE_FLOAT, 1, "quadratic");
            } else if (light->type == SPOT_LIGHT) {
                SpotLight *sl = dynamic_cast<SpotLight *>(light.get());
                shader.SetUniformLocation(sl->position.data(), VECTOR3, 1, "lightPos");
                shader.SetUniformLocation(sl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(sl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&sl->cutoff, SCALE_FLOAT, 1, "cutoff");
                shader.SetUniformLocation(&sl->outer_cutoff, SCALE_FLOAT, 1, "outer_cutoff");
                shader.SetUniformLocation(&sl->constant, SCALE_FLOAT, 1, "constant");
                shader.SetUniformLocation(&sl->linear, SCALE_FLOAT, 1, "linear");
                shader.SetUniformLocation(&sl->quadratic, SCALE_FLOAT, 1, "quadratic");
            }
            shader.SetUniformLocation(&(light->type), SCALE_INT, 1, "lightType");
            prepareRenderBuffer();
            shader.SetUniformLocation(&mg->second.material->type, SCALE_INT, 1, "material_type");
            mg->second.material->loadUniformData();

            GLuint EBO;
            glGenBuffers(1, &EBO);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, obj->getTriangleIndexBuffer()[mg->first].size() * sizeof(int),
                         obj->getTriangleIndexBuffer()[mg->first].data(), GL_STATIC_DRAW);
            glDrawElements(GL_TRIANGLES, obj->getTriangleIndexBuffer()[mg->first].size(), GL_UNSIGNED_INT, 0);

            glDeleteBuffers(1, &EBO);
            glDeleteVertexArrays(1, &VAO);
            glDeleteBuffers(1, &VBO);

            shader.shaderRelease();
        }
    }
}

ScreenSpaceReflectionPass::ScreenSpaceReflectionPass(PolygonMesh *obj_, GBuffer gbuffer_, Scene *scene_)
    : MeshRenderPass(obj_, scene_), gbuffer(gbuffer_) {
    std::string vert = vernon_base_dir + "shaders/ssr.vert";
    std::string frag = vernon_base_dir + "shaders/ssr.frag";
    shader.shaderInit(vert, frag);
}

void ScreenSpaceReflectionPass::render(int primitive_type) {
    Camera *camera = scene->getCamera();
    for (auto &l : scene->getLight()) {
        std::unique_ptr<Light> &light = l.second;
        shader.shaderBind();
        VernonMatrix4 model = obj->transform.getModelMatrix();
        VernonMatrix4 lightMVP = model * light->getLightVPMatrix();
        shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");

        shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
        shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");
        shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

        shader.SetUniformLocation(camera->position.data(), VECTOR3, 1, "uCameraPos");
        shader.SetUniformLocation(light->position.data(), VECTOR3, 1, "lightPos");
        if (light->type == DIRECTIONAL_LIGHT) {
            DirectionalLight *dl = dynamic_cast<DirectionalLight *>(light.get());
            shader.SetUniformLocation(dl->direction.data(), VECTOR3, 1, "uLightDir");
            shader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1, "uLightRadiance");
        } else if (light->type == POINT_LIGHT) {
            PointLight *pl = dynamic_cast<PointLight *>(light.get());
            shader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1, "intensity");
        }
        shader.SetUniformLocation(&(light->type), SCALE_INT, 1, "lightType");

        int diffuseMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&diffuseMap, SCALE_INT, 1, "uGDiffuse");
        Texture2D::bindTexture(GL_TEXTURE0 + diffuseMap, GL_TEXTURE_2D, gbuffer.diffuseTextureID);

        int depthMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&depthMap, SCALE_INT, 1, "uGDepth");
        Texture2D::bindTexture(GL_TEXTURE0 + depthMap, GL_TEXTURE_2D, gbuffer.depthTextureID);

        int normalMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&normalMap, SCALE_INT, 1, "uGNormalWorld");
        Texture2D::bindTexture(GL_TEXTURE0 + normalMap, GL_TEXTURE_2D, gbuffer.normalTextureID);

        int shadowMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&shadowMap, SCALE_INT, 1, "uGShadow");
        Texture2D::bindTexture(GL_TEXTURE0 + shadowMap, GL_TEXTURE_2D, gbuffer.shadowTextureID);

        int posMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&posMap, SCALE_INT, 1, "uGPosWorld");
        Texture2D::bindTexture(GL_TEXTURE0 + posMap, GL_TEXTURE_2D, gbuffer.posTextureID);

        prepareRenderBuffer();

        for (auto mg = obj->getMaterialGroup().begin(); mg != obj->getMaterialGroup().end(); ++mg) {
            GLuint EBO;
            glGenBuffers(1, &EBO);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, obj->getTriangleIndexBuffer()[mg->first].size() * sizeof(int),
                         obj->getTriangleIndexBuffer()[mg->first].data(), GL_STATIC_DRAW);
            glDrawElements(GL_TRIANGLES, obj->getTriangleIndexBuffer()[mg->first].size(), GL_UNSIGNED_INT, 0);
            glDeleteBuffers(1, &EBO);
        }
        glDeleteVertexArrays(1, &VAO);
        glDeleteBuffers(1, &VBO);

        shader.shaderRelease();
    }
}

ForwardRenderPass::ForwardRenderPass(Scene *scene_) : RenderPass(scene_) {}

ForwardRenderPass::ForwardRenderPass(GBuffer &buffer, Scene *scene_) : RenderPass(scene_), gbuffer(buffer) {}

void ForwardRenderPass::render(int primitive_type) {
    bool enableGlobalIllumination = false;
    Camera *camera = scene->getCamera();
    std::map<float, std::shared_ptr<Object>> sorted_objects;
    for (auto &obj : scene->getObjects()) {
        if (obj.second->isTransparent()) {
            // make depthest transparetn object sort in the front
            Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(obj.second->centroid);
            sorted_objects.insert({1.0 - ndc_pos.z(), obj.second});
        } else {
            // make opaque object sort in the front, index promise to less than -1
            sorted_objects.insert({-(obj.first + 2), obj.second});
        }
    }
    for (auto it = sorted_objects.begin(); it != sorted_objects.end(); ++it) {
        if (it->second->trait != VOXEL_MESH) {
            if (enableGlobalIllumination) {
                dynamic_pointer_cast<PolygonMesh>(it->second)->setGBuffer(gbuffer);
                dynamic_pointer_cast<PolygonMesh>(it->second)->enableGlobalIllumination();
            } else
                dynamic_pointer_cast<PolygonMesh>(it->second)->disableGlobalIllumination();
            dynamic_pointer_cast<PolygonMesh>(it->second)->render(scene->getRenderMode());
        }
    }
}

void CustomedRenderPass::render(int primitive_type) { render_func(); }

DeferredRenderPass::DeferredRenderPass() {}

void DeferredRenderPass::render(int primitive_type) {}

void registerRenderPasses() {
    RenderPassCreator<CascadedShadowMapPass, int, int, Scene *, int> shadowmap_creator;
    RenderPassCreator<GBufferPass, int, int, GLuint, Scene *> gbuffer_creator0;
    RenderPassCreator<GBufferPass, GLuint, Scene *> gbuffer_creator1;
    RenderPassCreator<ForwardRenderPass, Scene *> forwardrender_creator;
    RenderPassCreator<EnvironmentPass, Scene *> default_env_creator;
    RenderPassCreator<CubeMapEnvironmentPass, const std::vector<std::string> &, Scene *> cubemap_creator;
    RenderPassCreator<CustomedRenderPass, Scene *> customed_creator;
}

RenderGraph::RenderGraph() {}

void RenderGraph::setFixedThreadNumber(int thread_num) {}

void RenderGraph::finalize() { sequence = render_graph.topologicalSort(); }

void RenderGraph::clear() {
    for (auto it = render_passes.begin(); it != render_passes.end(); ++it) {
        delete (*it);
    }
    render_passes.clear();
}

void RenderGraph::render() {
    //    for (auto it = sequence.begin(); it != sequence.end(); ++it) {
    //        render_passes[*it]->render(0);
    //    }
    for (auto it = render_passes.begin(); it != render_passes.end(); ++it) {
        (*it)->render(0);
    }
}

RenderGraph::~RenderGraph() {
    //    for (auto it = sequence.begin(); it != sequence.end(); ++it) {
    //        delete render_passes[*it];
    //    }
    for (auto it = render_passes.begin(); it != render_passes.end(); ++it) {
        delete (*it);
    }
}

} // namespace Vernon
