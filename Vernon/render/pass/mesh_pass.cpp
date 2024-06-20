#include "mesh_pass.h"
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

void RenderGroup::addGroup(const std::shared_ptr<Geometry::PolygonMesh> &mesh, const MaterialGroup &mg) {
    std::vector<std::vector<int>> &faces_index = mesh->getFaceIndex();
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    std::unordered_map<int, Geometry::HalfEdgeFace *> &face_map = mesh->getFaces();
    material = mg.material;
    // Utils::println("material shader id={}", material->shader.getProgramID());
    // material = std::make_shared<BlinnPhongMaterial>();
    // {vertex_id, unique_vertex_id}
    std::unordered_map<int, size_t> vertex_id_to_unique_id;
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
        vertex_id_to_unique_id[vertex->vertex_id] = unique_vertex_idx;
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
            triangle_index_buffer.emplace_back(vertex_id_to_unique_id[index_0]);
            triangle_index_buffer.emplace_back(vertex_id_to_unique_id[index_1]);
            triangle_index_buffer.emplace_back(vertex_id_to_unique_id[index_2]);
        }
    }
}

void RenderGroup::render(RenderContext *context) {
    // Utils::println("render={}", material->name());
    Scene *scene = context->getResource<Scene *>("Scene");
    // Utils::println("scene={}", scene);
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    int max_light_num = 4;
    Eigen::Matrix4f model_mat;
    model_mat.setIdentity();

    Shader &shader = material->shader;
    // Utils::println("material type={}, render shader={}", material->type, shader.getProgramID());
    shader.shaderBind();
    shader.SetUniformLocation(&transparency, SCALAR_FLOAT, 1, "transparency");
    shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "depthMVP");
    // shadowmap parameter bind
    int i = 0;
    int shadow_map_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, "shadowMap");
    shadow_map.bindTexture(GL_TEXTURE0 + shadow_map_sampler);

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

    prepareRuntimeResource();
    // shader.SetUniformLocation(&mg->second.material->type, SCALAR_INT, 1, "material_type");
    material->loadUniformData();

    // GLuint EBO;
    // VernonOpenGLBackend.glBindVertexArray(VAO);
    // VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer.size() * sizeof(int),
                                     triangle_index_buffer.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer.size(), GL_UNSIGNED_INT, 0);

    // VernonOpenGLBackend.glBindVertexArray(0);
    // VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, 0);
    // VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);

    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

    shader.shaderRelease();
}

RenderGroup::~RenderGroup() {
    // VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    // VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    // VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
}

UnifiedSurfaceMeshPass::UnifiedSurfaceMeshPass(RenderContext *ctx)
    : RenderPass("Unified SurfaceMesh Pass"), context(ctx) {
    // update();
}

void UnifiedSurfaceMeshPass::update() {
    Scene *scene = context->getResource<Scene *>("Scene");
    Utils::println("scene={}", scene);
    opaque_groups.clear();
    transparent_groups.clear();
    sorted_transparent_groups.clear();
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    for (auto &obj : scene->getObjects()) {
        if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second->shape())) {
            auto mg = mesh->getMaterialGroup();
            Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(mesh->centroid());
            for (auto it = mg.begin(); it != mg.end(); ++it) {
                std::optional<Render::MaterialId> id = assets_manager.getMaterialId(it->second.material);
                if (!id.has_value()) {
                    Utils::println("should not here");
                    id = assets_manager.registerMaterial(it->second.material);
                }
                Utils::println("material id={}, name={}", id.value(), it->second.material->name());
                if (mesh->isTransparent()) {
                    transparent_groups[id.value()].addGroup(mesh, it->second);
                    transparent_groups[id.value()].transparency = mesh->transparency();
                } else {
                    opaque_groups[id.value()].addGroup(mesh, it->second);
                    opaque_groups[id.value()].transparency = mesh->transparency();
                }
            }
        }
    }
    // for (auto it = opaque_groups.begin(); it != opaque_groups.end(); ++it) {
    //     it->second.prepareRuntimeResource();
    // }
    Utils::println("opaque_groups size={}", opaque_groups.size());
}

void UnifiedSurfaceMeshPass::render(Scene *scene) {
    for (auto it = opaque_groups.begin(); it != opaque_groups.end(); ++it) {
        it->second.render(context);
    }
    for (auto it = sorted_transparent_groups.begin(); it != sorted_transparent_groups.end(); ++it) {
        transparent_groups[it->second].render(context);
    }
}

} // namespace Render
} // namespace Vernon