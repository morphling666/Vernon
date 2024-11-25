#include "mesh_pass.h"
#include "geometry/curve.h"
#include "logger/logger.h"
#include "scene/assets.h"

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
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, render_buffer.size() * sizeof(GLfloat), render_buffer.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                                              (void *)(3 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(1);
    VernonOpenGLBackend.glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                                              (void *)(6 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(2);
    VernonOpenGLBackend.glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                                              (void *)(8 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(3);
    // weight
    VernonOpenGLBackend.glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                                              (void *)(11 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(4);
    // joint size
    VernonOpenGLBackend.glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                                              (void *)(15 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(5);

    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer.size() * sizeof(int),
                                     triangle_index_buffer.data(), GL_STATIC_DRAW);
}

void RenderGroup::releaseRuntimeResource() {
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
}

void RenderGroup::addGroup(Geometry::PolygonMesh *mesh, const Geometry::MaterialGroup &mg) {
    std::vector<std::vector<int>> &faces_index = mesh->getFaceIndex();
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    std::unordered_map<int, Geometry::HalfEdgeFace *> &face_map = mesh->getFaces();
    material = mg.material;
    // {vertex_id, unique_vertex_id}
    // std::unordered_map<int, size_t> vertex_id_to_unique_id;
    for (auto vert_iter = mg.vertex_index.begin(); vert_iter != mg.vertex_index.end(); ++vert_iter) {
        Geometry::HalfEdgeVertex *vertex = vertex_map[*vert_iter];
        // position
        render_buffer.emplace_back(vertex->position.x());
        render_buffer.emplace_back(vertex->position.y());
        render_buffer.emplace_back(vertex->position.z());
        // normal
        render_buffer.emplace_back(vertex->normal.x());
        render_buffer.emplace_back(vertex->normal.y());
        render_buffer.emplace_back(vertex->normal.z());
        // texcoord
        // TODO: one vertex may have multiple texcoord
        render_buffer.emplace_back(vertex->tex.x());
        render_buffer.emplace_back(vertex->tex.y());
        // IBL data, keep 0 now
        // TODO: add IBL data
        render_buffer.emplace_back(0);
        render_buffer.emplace_back(0);
        render_buffer.emplace_back(0);
        // skin data
        int joint_size = vertex->skin.joints.size();
        render_buffer.emplace_back(joint_size ? vertex->skin.weights[0] : 0.25);
        render_buffer.emplace_back(joint_size ? vertex->skin.weights[1] : 0.25);
        render_buffer.emplace_back(joint_size ? vertex->skin.weights[2] : 0.25);
        render_buffer.emplace_back(joint_size ? vertex->skin.weights[3] : 0.25);
        // joint size
        render_buffer.emplace_back(static_cast<float>(joint_size));
        vertex_id_to_unique_id[mesh][vertex->vertex_id] = unique_vertex_idx;
        unique_vertex_idx += 1;
    }
    for (auto face_iter = mg.face_index.begin(); face_iter != mg.face_index.end(); ++face_iter) {
        int j = *face_iter;
        int face_vertex_size = faces_index[j].size();
        // temporal assume face always convex
        // TODO: triangulation with face, maybe fill-hole algo
        for (int i = 1; i < face_vertex_size - 1; ++i) {
            int index_0 = faces_index[j][0];
            int index_1 = faces_index[j][i];
            int index_2 = faces_index[j][i + 1];
            triangle_index_buffer.emplace_back(vertex_id_to_unique_id[mesh][index_0]);
            triangle_index_buffer.emplace_back(vertex_id_to_unique_id[mesh][index_1]);
            triangle_index_buffer.emplace_back(vertex_id_to_unique_id[mesh][index_2]);
        }
    }
}

void RenderGroup::updateGroup(Geometry::PolygonMesh *mesh, const Geometry::MaterialGroup &mg, int mask) {
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    // {vertex_id, unique_vertex_id}
    size_t elem_per_vertex = 16;
    for (auto vert_iter = mg.vertex_index.begin(); vert_iter != mg.vertex_index.end(); ++vert_iter) {
        Geometry::HalfEdgeVertex *vertex = vertex_map[*vert_iter];
        size_t buffer_vid = vertex_id_to_unique_id[mesh][vertex->vertex_id];
        size_t offset = buffer_vid * elem_per_vertex;
        // position
        if (mask & VERTEX_UPDATE) {
            render_buffer[offset] = vertex->position.x();
            render_buffer[offset + 1] = vertex->position.y();
            render_buffer[offset + 2] = vertex->position.z();
        }
        // normal
        if (mask & NORMAL_UPDATE) {
            render_buffer[offset + 3] = vertex->normal.x();
            render_buffer[offset + 4] = vertex->normal.y();
            render_buffer[offset + 5] = vertex->normal.z();
        }
        // texcoord
        if (mask & TEX_COORD_UPDATE) {
            // TODO: one vertex may have multiple texcoord
            render_buffer[offset + 6] = vertex->tex.x();
            render_buffer[offset + 7] = vertex->tex.y();
        }
        // IBL data, keep 0 now
        // TODO: add IBL data
        render_buffer[offset + 8] = 0;
        render_buffer[offset + 9] = 0;
        render_buffer[offset + 10] = 0;
        // skin data
        int joint_size = vertex->skin.joints.size();
        render_buffer[offset + 11] = joint_size ? vertex->skin.weights[0] : 0.25;
        render_buffer[offset + 12] = joint_size ? vertex->skin.weights[1] : 0.25;
        render_buffer[offset + 13] = joint_size ? vertex->skin.weights[2] : 0.25;
        render_buffer[offset + 14] = joint_size ? vertex->skin.weights[3] : 0.25;
        // joint size
        render_buffer[offset + 15] = static_cast<float>(joint_size);
    }
}

void RenderGroup::removeGroup(Geometry::PolygonMesh *mesh, const Geometry::MaterialGroup &mg) {}

void RenderGroup::render(RenderContext *context) {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    int max_light_num = 4;
    Eigen::Matrix4f model_mat;
    model_mat.setIdentity();

    Shader &shader = material->shader;
    shader.shaderBind();
    shader.SetUniformLocation(&transparency, SCALAR_FLOAT, 1, "transparency");
    shader.SetUniformLocation(lightMVP[0].data(), MATRIX4x4, 1, "lightMVP");
    // shadowmap parameter bind
    int shadow_map_slice = shadow_map.size();
    shader.SetUniformLocation(&shadow_map_slice, SCALAR_INT, 1, "cascaded_level");
    for (int slice_id = 0; slice_id < shadow_map_slice; ++slice_id) {
        int shadow_map_sampler = shader.allocateSamplerID();
        shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, Utils::format("shadowMap[{}]", slice_id));
        // Utils::println("shadow texture id={}", shadow_map[slice_id].textureId());
        shadow_map[slice_id].bindTexture(GL_TEXTURE0 + shadow_map_sampler);
    }
    int i = 0;
    shader.SetUniformLocation(&i, SCALAR_INT, 1, "light_id");
    // camera parameter bind
    shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
    shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(camera->position().data(), VECTOR3, 1, "cameraPos");

    // light parameter bind
    int light_num = std::min<int>(max_light_num, scene->getLights().size());
    shader.SetUniformLocation(&light_num, SCALAR_INT, 1, "light_num");
    for (auto &light : scene->getLights()) {
        if (i >= max_light_num)
            break;
        LightType light_type = light->type();
        shader.SetUniformLocation(&light_type, SCALAR_INT, 1, Utils::format("lights[{}].type", i));
        if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            // shader.SetUniformLocation(camera->direction.data(), VECTOR3, 1, "lightDir");
            shader.SetUniformLocation(dl->direction().data(), VECTOR3, 1, Utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(dl->radiance().data(), VECTOR3, 1, Utils::format("lights[{}].radiance", i));
        } else if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            shader.SetUniformLocation(sl->position().data(), VECTOR3, 1, Utils::format("lights[{}].position", i));
            shader.SetUniformLocation(sl->direction().data(), VECTOR3, 1, Utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(sl->intensity().data(), VECTOR3, 1, Utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&sl->inner(), SCALAR_FLOAT, 1, Utils::format("lights[{}].cutoff", i));
            shader.SetUniformLocation(&sl->outer(), SCALAR_FLOAT, 1, Utils::format("lights[{}].outer_cutoff", i));
            shader.SetUniformLocation(&sl->attenuation().constant, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&sl->attenuation().linear, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&sl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].quadratic", i));
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            shader.SetUniformLocation(pl->position().data(), VECTOR3, 1, Utils::format("lights[{}].position", i));
            shader.SetUniformLocation(pl->intensity().data(), VECTOR3, 1, Utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&pl->attenuation().constant, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&pl->attenuation().linear, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&pl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      Utils::format("lights[{}].quadratic", i));
        }
        ++i;
    }

    material->loadUniformData();
    // prepare vao, vbo and veo
    prepareRuntimeResource();

    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer.size(), GL_UNSIGNED_INT, 0);

    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

    shader.shaderRelease();
}

void RenderGroup::setShadowMap(const std::vector<Texture2D> &texture) { shadow_map = texture; }

void RenderGroup::setLightVP(const std::vector<Eigen::Matrix4f> &lightVP) { lightMVP = lightVP; }

void RenderGroup::renderShadowMap(RenderContext *ctx) {
    // prepare vao, vbo and veo
    prepareRuntimeResource();
    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer.size(), GL_UNSIGNED_INT, 0);

    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
}

RenderGroup::~RenderGroup() {}

SurfaceMeshPass::SurfaceMeshPass(RenderContext *ctx) : RenderPass("SurfaceMesh Pass"), context(ctx) {}

void SurfaceMeshPass::setShadowMap(const std::vector<Texture2D> &texture) {
    for (auto it = opaque_groups.begin(); it != opaque_groups.end(); ++it) {
        it->second.setShadowMap(texture);
    }
    for (auto it = sorted_transparent_groups.begin(); it != sorted_transparent_groups.end(); ++it) {
        transparent_groups[it->second].setShadowMap(texture);
    }
}

void SurfaceMeshPass::setLightVP(const std::vector<Eigen::Matrix4f> &lightVP) {
    for (auto it = opaque_groups.begin(); it != opaque_groups.end(); ++it) {
        it->second.setLightVP(lightVP);
    }
    for (auto it = sorted_transparent_groups.begin(); it != sorted_transparent_groups.end(); ++it) {
        transparent_groups[it->second].setLightVP(lightVP);
    }
}

void SurfaceMeshPass::update() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    opaque_groups.clear();
    transparent_groups.clear();
    sorted_transparent_groups.clear();
    for (auto &obj : scene->getObjects()) {
        for (auto &child : obj->children()) {
            if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(child)) {
                auto mg = mesh->getMaterialGroup();
                Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(mesh->center());
                for (auto it = mg.begin(); it != mg.end(); ++it) {
                    std::optional<Render::MaterialId> id = assets_manager.getMaterialId(it->second.material);
                    if (!id.has_value()) {
                        id = assets_manager.registerMaterial(it->second.material);
                    }
                    if (mesh->isTransparent()) {
                        transparent_groups[id.value()].addGroup(mesh, it->second);
                        transparent_groups[id.value()].transparency = mesh->transparency();
                        /// deeper object render first, ndc space 1.0 is most far away from camera, -1.0 is most near
                        /// from camera
                        sorted_transparent_groups.insert({1.0 - ndc_pos.z(), id.value()});
                    } else {
                        opaque_groups[id.value()].addGroup(mesh, it->second);
                        opaque_groups[id.value()].transparency = mesh->transparency();
                    }
                }
            }
        }
    }
}

void SurfaceMeshPass::transparentGroupsUpdate() {
    Scene *scene = context->scene;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    sorted_transparent_groups.clear();
    for (auto &obj : scene->getObjects()) {
        for (auto &child : obj->children()) {
            if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(child)) {
                auto mg = mesh->getMaterialGroup();
                Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(mesh->center());
                for (auto it = mg.begin(); it != mg.end(); ++it) {
                    std::optional<Render::MaterialId> id = assets_manager.getMaterialId(it->second.material);
                    // material id must be generated when adding object
                    assert(id.has_value());
                    if (mesh->isTransparent()) {
                        /// deeper object render first, ndc space 1.0 is most far away from camera, -1.0 is most near
                        /// from camera
                        sorted_transparent_groups.insert({1.0 - ndc_pos.z(), id.value()});
                    }
                }
            }
        }
    }
}

void SurfaceMeshPass::addObject(Object *object) {
    // only add polygonmesh
    object->geometries().visit([this](auto &&geo) {
        if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(geo)) {
            addSurfaceMesh(mesh);
        }
    });
    // for (auto &geo : object->geometries()) {
    //     if (std::holds_alternative<Geometry::PolygonMesh>(geo.second)) {
    //         addSurfaceMesh(&std::get<Geometry::PolygonMesh>(geo.second));
    //     }
    // }
}

void SurfaceMeshPass::updateObject(Object *object) {
    // only remove polygonmesh
    object->geometries().visit([this](auto &&geo) {
        if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(geo)) {
            addSurfaceMesh(mesh);
        }
    });
    // for (auto &geo : object->geometries()) {
    //     if (std::holds_alternative<Geometry::PolygonMesh>(geo.second)) {
    //         addSurfaceMesh(&std::get<Geometry::PolygonMesh>(geo.second));
    //     }
    // }
}

void SurfaceMeshPass::removeObject(Object *object) {
    // only remove polygonmesh
    object->geometries().visit([this](auto &&geo) {
        if (auto mesh = dynamic_cast<Geometry::PolygonMesh *>(geo)) {
            addSurfaceMesh(mesh);
        }
    });
}

void SurfaceMeshPass::addSurfaceMesh(Geometry::PolygonMesh *mesh) {
    bool transparent = mesh->isTransparent();
    transparent_group[mesh] = transparent;
    auto &mg = mesh->getMaterialGroup();
    for (auto it = mg.begin(); it != mg.end(); ++it) {
        std::optional<Render::MaterialId> id = assets_manager.getMaterialId(it->second.material);
        if (!id.has_value()) {
            id = assets_manager.registerMaterial(it->second.material);
        }
        if (transparent) {
            transparent_groups[id.value()].addGroup(mesh, it->second);
            transparent_groups[id.value()].transparency = mesh->transparency();
            it->second.render_group = &transparent_groups[id.value()];
        } else {
            opaque_groups[id.value()].addGroup(mesh, it->second);
            opaque_groups[id.value()].transparency = mesh->transparency();
            it->second.render_group = &opaque_groups[id.value()];
        }
    }
}

void SurfaceMeshPass::updateSurfaceMesh(Geometry::PolygonMesh *mesh) {
    if (transparent_group.count(mesh)) {
        bool transparent = transparent_group[mesh];
        auto mg = mesh->getMaterialGroup();
        for (auto it = mg.begin(); it != mg.end(); ++it) {
            std::optional<Render::MaterialId> id = assets_manager.getMaterialId(it->second.material);
            if (!id.has_value()) {
                id = assets_manager.registerMaterial(it->second.material);
            }
            if (transparent) {
                transparent_groups[id.value()].updateGroup(mesh, it->second,
                                                           VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
                transparent_groups[id.value()].transparency = mesh->transparency();
            } else {
                opaque_groups[id.value()].updateGroup(mesh, it->second,
                                                      VERTEX_UPDATE | NORMAL_UPDATE | TEX_COORD_UPDATE);
                opaque_groups[id.value()].transparency = mesh->transparency();
            }
        }
    }
}

void SurfaceMeshPass::removeSurfaceMesh(Geometry::PolygonMesh *mesh) {
    if (transparent_group.count(mesh)) {
        bool transparent = transparent_group[mesh];
        auto mg = mesh->getMaterialGroup();
        for (auto it = mg.begin(); it != mg.end(); ++it) {
            std::optional<Render::MaterialId> id = assets_manager.getMaterialId(it->second.material);
            if (!id.has_value()) {
                id = assets_manager.registerMaterial(it->second.material);
            }
            if (transparent) {
                transparent_groups[id.value()].removeGroup(mesh, it->second);
            } else {
                opaque_groups[id.value()].removeGroup(mesh, it->second);
            }
        }
    }
}

void SurfaceMeshPass::render(Scene *scene) {
    // const FrameBuffer &framebuffer = scene->framebuffer();
    // VernonOpenGLBackend.glViewport(0, 0, framebuffer.width(), framebuffer.height());
    // framebuffer.bind();
    // VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    for (auto it = opaque_groups.begin(); it != opaque_groups.end(); ++it) {
        it->second.render(context);
    }
    for (auto it = sorted_transparent_groups.begin(); it != sorted_transparent_groups.end(); ++it) {
        transparent_groups[it->second].render(context);
    }
    // framebuffer.unbind();
}

void SurfaceMeshPass::renderShadowMap() {
    for (auto it = opaque_groups.begin(); it != opaque_groups.end(); ++it) {
        it->second.renderShadowMap(context);
    }
    for (auto it = sorted_transparent_groups.begin(); it != sorted_transparent_groups.end(); ++it) {
        transparent_groups[it->second].renderShadowMap(context);
    }
}

} // namespace Render
} // namespace Vernon