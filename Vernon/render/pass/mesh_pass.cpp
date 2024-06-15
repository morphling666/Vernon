#include "mesh_pass.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

void RenderGroup::prepareRuntimeResource() {
    // std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    // for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
    //     int i = it->first;
    //     // weight
    //     int joint_size = it->second->skin.joints.size();
    //     if (joint_size) {
    //         Eigen::Vector4f s_pos =
    //             Eigen::Vector4f(it->second->position.x(), it->second->position.y(), it->second->position.z(), 1.0);
    //         Eigen::Vector4f s_norm =
    //             Eigen::Vector4f(it->second->normal.x(), it->second->normal.y(), it->second->normal.z(), 1.0);
    //         Eigen::Matrix4f skinMatrix = Eigen::Matrix4f::Identity();
    //         for (int j = 0; j < joint_size; ++j) {
    //             skinMatrix += it->second->skin.weights[j] * it->second->skin.joints[j]->jointMatrix;
    //         }
    //         s_pos = skinMatrix * s_pos;
    //         // cout<<s_pos.x<<" "<<s_pos.y<<" "<<s_pos.z<<endl;
    //         // s_norm = skinMatrix * s_norm;
    //         render_buffer[i * 16] = s_pos.x();
    //         render_buffer[i * 16 + 1] = s_pos.y();
    //         render_buffer[i * 16 + 2] = s_pos.z();
    //         render_buffer[i * 16 + 3] = s_norm.x();
    //         render_buffer[i * 16 + 4] = s_norm.y();
    //         render_buffer[i * 16 + 5] = s_norm.z();
    //     }
    // }
    // VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    // VernonOpenGLBackend.glGenBuffers(1, &VBO);
    // VernonOpenGLBackend.glBindVertexArray(VAO);
    // VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    // VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, render_buffer.size() * sizeof(GLfloat), render_buffer.data(),
    //                                  GL_STATIC_DRAW);
    // VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)0);
    // VernonOpenGLBackend.glEnableVertexAttribArray(0);
    // VernonOpenGLBackend.glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
    //                                           (void *)(3 * sizeof(float)));
    // VernonOpenGLBackend.glEnableVertexAttribArray(1);
    // VernonOpenGLBackend.glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
    //                                           (void *)(6 * sizeof(float)));
    // VernonOpenGLBackend.glEnableVertexAttribArray(2);
    // VernonOpenGLBackend.glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
    //                                           (void *)(8 * sizeof(float)));
    // VernonOpenGLBackend.glEnableVertexAttribArray(3);
    // // weight
    // VernonOpenGLBackend.glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
    //                                           (void *)(11 * sizeof(float)));
    // VernonOpenGLBackend.glEnableVertexAttribArray(4);
    // // joint size
    // VernonOpenGLBackend.glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
    //                                           (void *)(15 * sizeof(float)));
    // VernonOpenGLBackend.glEnableVertexAttribArray(5);
}

UnifiedSurfaceMeshPass::UnifiedSurfaceMeshPass(RenderContext *ctx)
    : RenderPass("Unified SurfaceMesh Pass"), context(ctx) {
    update();
}

void UnifiedSurfaceMeshPass::update() {
    // Scene *scene = context->getResource<Scene *>("Scene");
    // auto &cull_faces = scene->queryCullingFaces();
    // std::unordered_map<std::string, UnifiedMaterialGroup> mg;

    // for (auto &face : cull_faces) {
    //     ObjectId id = scene->getObjectId(face.first).value();
    //     auto obj = scene->getObjectById(id);
    //     if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj->shape())) {
    //         for (auto &fid: face.second) {
    //             mg[mesh->getFaces()[fid]->material_group->name].mesh_groups[mesh.get()].insert()
    //         }
    //     }
    // }
}

void UnifiedSurfaceMeshPass::render() {
    // Scene *scene = context->getResource<Scene *>("Scene");
    // Eigen::Matrix4f model;
    // model.setIdentity();
    // std::shared_ptr<Camera> camera = scene->getActiveCamera();
    // for (auto &light: scene->getLights()) {
    //     for (auto &group: render_groups) {
    //         Shader &shader = group.material->shader;
    //         shader.shaderBind();
    //         shader.SetUniformLocation(&mesh->transparency(), SCALAR_FLOAT, 1, "transparency");
    //         // shader.SetUniformLocation(&mesh->transparency(), SCALAR_FLOAT, 1, "transparency");
    //         // set shadow map parameters
    //         shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "depthMVP");
    //         int shadow_map_sampler = shader.allocateSamplerID();
    //         shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, "shadowMap");
    //         shadow_map.bindTexture(shadow_map_sampler);
    //         // set camera parameters
    //         shader.SetUniformLocation((void *)camera->projection().data(), MATRIX4x4, 1, "projection");
    //         shader.SetUniformLocation(model.data(), MATRIX4x4, 1, "model");
    //         shader.SetUniformLocation((void *)camera->view().data(), MATRIX4x4, 1, "view");

    //         shader.SetUniformLocation((void *)camera->position().data(), VECTOR3, 1, "cameraPos");
    //         // set light parameters
    //         if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
    //             shader.SetUniformLocation(dl->direction().data(), VECTOR3, 1, "lightDir");
    //             shader.SetUniformLocation(dl->radiance().data(), VECTOR3, 1, "lightRadiance");
    //         } else if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
    //             shader.SetUniformLocation(sl->position().data(), VECTOR3, 1, "lightPos");
    //             shader.SetUniformLocation(sl->direction().data(), VECTOR3, 1, "lightDir");
    //             shader.SetUniformLocation(sl->intensity().data(), VECTOR3, 1, "intensity");
    //             shader.SetUniformLocation(&sl->inner(), SCALAR_FLOAT, 1, "cutoff");
    //             shader.SetUniformLocation(&sl->outer(), SCALAR_FLOAT, 1, "outer_cutoff");
    //             shader.SetUniformLocation(&sl->attenuation().constant, SCALAR_FLOAT, 1, "constant");
    //             shader.SetUniformLocation(&sl->attenuation().linear, SCALAR_FLOAT, 1, "linear");
    //             shader.SetUniformLocation(&sl->attenuation().quadratic, SCALAR_FLOAT, 1, "quadratic");
    //         } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
    //             shader.SetUniformLocation(pl->position().data(), VECTOR3, 1, "lightPos");
    //             shader.SetUniformLocation(pl->intensity().data(), VECTOR3, 1, "intensity");
    //             shader.SetUniformLocation(&pl->attenuation().constant, SCALAR_FLOAT, 1, "constant");
    //             shader.SetUniformLocation(&pl->attenuation().linear, SCALAR_FLOAT, 1, "linear");
    //             shader.SetUniformLocation(&pl->attenuation().quadratic, SCALAR_FLOAT, 1, "quadratic");
    //         }
    //         LightType light_type = light->type();
    //         shader.SetUniformLocation(&light_type, SCALAR_INT, 1, "lightType");
    //         group.prepareRuntimeResource();
    //         // shader.SetUniformLocation(&mg->second.material->type, SCALAR_INT, 1, "material_type");
    //         group.material->loadUniformData();
    //         // drawcall
    //         GLuint EBO;
    //         VernonOpenGLBackend.glGenBuffers(1, &EBO);
    //         VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    //         VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER,
    //                                          group.triangle_index_buffer.size() * sizeof(int),
    //                                          group.triangle_index_buffer.data(), GL_STATIC_DRAW);
    //         VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, group.triangle_index_buffer.size(), GL_UNSIGNED_INT,
    //                                            0);

    //         VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    //         VernonOpenGLBackend.glDeleteVertexArrays(1, &group.VAO);
    //         VernonOpenGLBackend.glDeleteBuffers(1, &group.VBO);

    //         shader.shaderRelease();
    //     }
    // }
}

} // namespace Render
} // namespace Vernon