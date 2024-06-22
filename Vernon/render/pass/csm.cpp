#include "csm.h"
#include "env.h"

namespace Vernon {
namespace Render {

CascadedShadowMapPass::CascadedShadowMapPass(const std::string_view &name, int width, int height, int slice)
    : RenderPass(name), resolution_width(width), resolution_height(height), cascaded_slice(slice),
      _framebuffer(width, height) {

    std::string vert = vernon_base_dir + "shaders/shadow_map.vert";
    std::string frag = vernon_base_dir + "shaders/shadow_map.frag";
    shader.shaderInit(vert, frag);

    for (int i = 0; i < cascaded_slice; ++i) {
        GLTexImage2D tex_image;
        tex_image.size = {width, height};
        tex_image.internalformat = GL_DEPTH_COMPONENT32;
        tex_image.format = GL_DEPTH_COMPONENT;
        tex_image.type = GL_FLOAT;
        _framebuffer.attachTexture(tex_image, GL_DEPTH_ATTACHMENT);
    }
    _framebuffer.build();
    // VernonOpenGLBackend.glGenFramebuffers(1, &shadowmap_framebuffer);
    // VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, shadowmap_framebuffer);
    // GLuint shadow_map_id;
    // VernonOpenGLBackend.glGenTextures(1, &shadow_map_id);
    // VernonOpenGLBackend.glBindTexture(GL_TEXTURE_2D, shadow_map_id);

    // VernonOpenGLBackend.glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, resolution_width, resolution_height, 0, GL_RGBA,
    //                                  GL_FLOAT, 0);
    // VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    // VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    // VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    // VernonOpenGLBackend.glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    // VernonOpenGLBackend.glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, shadow_map_id, 0);
    // GLuint attachments[1] = {GL_COLOR_ATTACHMENT0};
    // VernonOpenGLBackend.glDrawBuffers(1, attachments);
    // GLuint rboDepth;
    // VernonOpenGLBackend.glGenRenderbuffers(1, &rboDepth);
    // VernonOpenGLBackend.glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
    // VernonOpenGLBackend.glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, resolution_width,
    // resolution_height); VernonOpenGLBackend.glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
    // GL_RENDERBUFFER, rboDepth);

    // if (VernonOpenGLBackend.glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    //     std::cout << "shadow map framebuffer not complete!" << std::endl;
    //     VernonOpenGLBackend.glDeleteTextures(1, &shadow_map_id);
    //     VernonOpenGLBackend.glDeleteRenderbuffers(1, &rboDepth);
    //     VernonOpenGLBackend.glDeleteBuffers(1, attachments);
    //     VernonOpenGLBackend.glDeleteFramebuffers(1, &shadowmap_framebuffer);
    //     return;
    // }
    // shadow_texture[0] = shadow_map_id;
}

const Texture2D &CascadedShadowMapPass::getShadowTexture(int slice_id) const {
    return _framebuffer.texture(GL_DEPTH_ATTACHMENT);
}

void CascadedShadowMapPass::update() {}

void CascadedShadowMapPass::render(Scene *scene) {
    VernonOpenGLBackend.glViewport(0, 0, resolution_width, resolution_height);
    _framebuffer.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    shader.shaderBind();
    // for (int i = 0; i < cascaded_slice; ++i) {
    // Geometry::BoundBox3f aabb_orig = scene->getBoundBox();
    //     Eigen::Matrix4f &lightVP = it->second->calcLightVPMatrix(aabb_orig.minVertex(), aabb_orig.maxVertex());
    //     for (auto &obj : scene->getObjects()) {
    //         if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second->shape())) {
    //             Eigen::Matrix4f obj_model = Eigen::Matrix4f::Identity();
    //             Eigen::Matrix4f lightMVP = lightVP * obj_model;
    //             shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "lightMVP");
    //             mesh->setShadowMap(lightMVP, shadow_texture[0]);
    //             mesh->renderShadowMap();
    //         }
    //     }
    // }
    shader.shaderRelease();
    // restore framebuffer
    _framebuffer.unbind();
}

} // namespace Render
} // namespace Vernon