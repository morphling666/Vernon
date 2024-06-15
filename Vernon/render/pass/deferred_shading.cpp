#include "deferred_shading.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

GeometryPass::GeometryPass(const std::string_view &name, RenderContext *ctx) : RenderPass(name), context(ctx) {

    std::string vert = vernon_base_dir + "shaders/deferred_shaing/geometry_pass.vert";
    std::string frag = vernon_base_dir + "shaders/deferred_shaing/geometry_pass.frag";
    shader.shaderInit(vert, frag);
    GLTexImage2D tex_image;
    tex_image.internalformat = GL_RGBA16F;
    tex_image.format = GL_RGBA;
    tex_image.type = GL_FLOAT;
    tex_image.size = {gbuffer.width(), gbuffer.height()};
    gbuffer.attachTexture(tex_image, GL_COLOR_ATTACHMENT0)
        .attachRenderBuffer(GL_DEPTH24_STENCIL8, GL_DEPTH_STENCIL_ATTACHMENT)
        .build();
}

void GeometryPass::update() {
    // Scene *scene = context->getResource<Scene *>("Scene");
    // camera = scene->getCamera();
    // culling_faces = scene->faceCulling(scene->getCamera()->getViewField());
}

void GeometryPass::render(Scene *scene) {
    shader.shaderBind();
    VernonOpenGLBackend.glViewport(0, 0, gbuffer.width(), gbuffer.height());
    gbuffer.bind();
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // std::unordered_map<int, std::unique_ptr<Light>> &lights = scene->getLight();
    // Geometry::BoundBox3f aabb_orig = scene->getBoundBox();
    // for (auto it = lights.begin(); it != lights.end(); ++it) {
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
    gbuffer.unbind();
    // VernonOpenGLBackend.glViewport(0, 0, 2 * scene->width(), 2 * scene->height());
    // VernonOpenGLBackend.glBindFramebuffer(GL_FRAMEBUFFER, scene->framebuffer().framebufferId());
    // VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
}

} // namespace Render
} // namespace Vernon