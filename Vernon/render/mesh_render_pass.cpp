#include "mesh_render_pass.h"
#include "backends/OpenGL/opengl_impl.h"
#include "logger/logger.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

void UnifiedMeshRenderPass::renderFace(Scene *scene) {
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    int transparency = 0;
    for (auto &l : scene->getLight()) {
        std::unique_ptr<Light> &light = l.second;
        for (auto it = render_groups.begin(); it != render_groups.end(); ++it) {
            Shader &shader = it->second.material->shader;
            shader.shaderBind();
            shader.SetUniformLocation(&transparency, SCALAR_FLOAT, 1, "transparency");
            shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "depthMVP");
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, "shadowMap");

            Texture2D::bindTexture(GL_TEXTURE0 + shadow_map_sampler, GL_TEXTURE_2D, shadow_map);

            shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
            shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
            shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

            shader.SetUniformLocation(camera->position.data(), VECTOR3, 1, "cameraPos");
            shader.SetUniformLocation(light->position.data(), VECTOR3, 1, "lightPos");
            if (light->type == DIRECTIONAL_LIGHT) {
                DirectionalLight *dl = dynamic_cast<DirectionalLight *>(light.get());
                shader.SetUniformLocation(camera->direction.data(), VECTOR3, 1, "lightDir");
                // shader.SetUniformLocation(dl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1, "lightRadiance");
            } else if (light->type == POINT_LIGHT) {
                PointLight *pl = dynamic_cast<PointLight *>(light.get());
                shader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&pl->constant, SCALAR_FLOAT, 1, "constant");
                shader.SetUniformLocation(&pl->linear, SCALAR_FLOAT, 1, "linear");
                shader.SetUniformLocation(&pl->quadratic, SCALAR_FLOAT, 1, "quadratic");
            } else if (light->type == SPOT_LIGHT) {
                SpotLight *sl = dynamic_cast<SpotLight *>(light.get());
                shader.SetUniformLocation(sl->position.data(), VECTOR3, 1, "lightPos");
                shader.SetUniformLocation(sl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(sl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&sl->cutoff, SCALAR_FLOAT, 1, "cutoff");
                shader.SetUniformLocation(&sl->outer_cutoff, SCALAR_FLOAT, 1, "outer_cutoff");
                shader.SetUniformLocation(&sl->constant, SCALAR_FLOAT, 1, "constant");
                shader.SetUniformLocation(&sl->linear, SCALAR_FLOAT, 1, "linear");
                shader.SetUniformLocation(&sl->quadratic, SCALAR_FLOAT, 1, "quadratic");
            }
            shader.SetUniformLocation(&(light->type), SCALAR_INT, 1, "lightType");
            // prepareRuntimeResource();
            shader.SetUniformLocation(&it->second.material->type, SCALAR_INT, 1, "material_type");
            it->second.material->loadUniformData();

            GLuint EBO;
            VernonOpenGLBackend.glGenBuffers(1, &EBO);
            VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                             it->second.triangle_index_buffer.size() * sizeof(int),
                                             it->second.triangle_index_buffer.data(), GL_STATIC_DRAW);
            VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, it->second.triangle_index_buffer.size(), GL_UNSIGNED_INT,
                                               0);

            VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
            VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
            VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

            shader.shaderRelease();
        }
    }
}

MeshRenderPass::MeshRenderPass(Geometry::PolygonMesh *mesh, int mode)
    : ObjectRenderPass(mesh->name() + "_pass"), mesh(mesh), render_mode(mode) {
    initShader();
    updateWholeMeshRenderInfo();
    render_face_func = [&](Scene *scene) { renderFace(scene); };
}

MeshRenderPass::MeshRenderPass(const std::string_view &name, Geometry::PolygonMesh *mesh, int mode)
    : ObjectRenderPass(name), mesh(mesh), render_mode(mode) {
    initShader();
    updateWholeMeshRenderInfo();
    render_face_func = [&](Scene *scene) { renderFace(scene); };
}

void MeshRenderPass::initShader() {
    std::string vert = vernon_base_dir + "shaders/default_vertex.vert";
    std::string frag = vernon_base_dir + "shaders/default_vertex.frag";
    vertex_shader.shaderInit(vert, frag);
    vert = vernon_base_dir + "shaders/default_edge.vert";
    frag = vernon_base_dir + "shaders/default_edge.frag";
    edge_shader.shaderInit(vert, frag);

    vert = vernon_base_dir + "shaders/ssr.vert";
    frag = vernon_base_dir + "shaders/ssr.frag";
    GlobalIllumionShader.shaderInit(vert, frag);

    vert = vernon_base_dir + "shaders/highlight/vertex_highlight.vert";
    frag = vernon_base_dir + "shaders/highlight/vertex_highlight.frag";
    vertex_hightlight_shader.shaderInit(vert, frag);

    vert = vernon_base_dir + "shaders/highlight/edge_highlight.vert";
    frag = vernon_base_dir + "shaders/highlight/edge_highlight.frag";
    edge_hightlight_shader.shaderInit(vert, frag);

    vert = vernon_base_dir + "shaders/highlight/face_highlight.vert";
    frag = vernon_base_dir + "shaders/highlight/face_highlight.frag";
    face_hightlight_shader.shaderInit(vert, frag);
}

void MeshRenderPass::updateRenderInfo(int update_mode) {
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (update_mode & 0x1) {
            render_buffer[i * 16] = vertex_map[i]->position.x();
            render_buffer[i * 16 + 1] = vertex_map[i]->position.y();
            render_buffer[i * 16 + 2] = vertex_map[i]->position.z();
        }
        if (update_mode & 0x2) {
            render_buffer[i * 16 + 3] = vertex_map[i]->normal.x();
            render_buffer[i * 16 + 4] = vertex_map[i]->normal.y();
            render_buffer[i * 16 + 5] = vertex_map[i]->normal.z();
        }
        if (update_mode & 0x4) {
            render_buffer[i * 16 + 6] = vertex_map[i]->tex.x();
            render_buffer[i * 16 + 7] = vertex_map[i]->tex.y();
        }
        // if ((update_mode & 0x8) && viewers) {
        //     unordered_map<int, vector<float>> light_transport_coeff = viewers->getLightTransportCoeff(this);
        //     vector<float> &light_coeff = viewers->getLightCoeff();
        //     Vector3f La(0.0f, 0.0f, 0.0f);
        //     for (int order = 0; order < light_coeff.size() / 3; ++order) {
        //         Vector3f tmp(light_coeff[3 * order], light_coeff[3 * order + 1], light_coeff[3 * order + 2]);
        //         La += tmp * light_transport_coeff[i][order];
        //     }
        //     render_buffer[16 * i + 8] = La.x();
        //     render_buffer[16 * i + 9] = La.y();
        //     render_buffer[16 * i + 10] = La.z();
        // }
    }
    int unique_vertex_idx = 0;
    std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
    std::vector<std::vector<int>> &faces_index = mesh->getFaceIndex();
    std::unordered_map<int, Geometry::HalfEdgeFace *> &face_map = mesh->getFaces();
    for (auto group = material_group.begin(); group != material_group.end(); ++group) {
        for (auto face_iter = group->second.face_index.begin(); face_iter != group->second.face_index.end();
             ++face_iter) {
            int j = *face_iter;
            int face_vertex_size = faces_index[j].size();
            for (int i = 1; i < face_vertex_size - 1; ++i) {
                int index_0 = faces_index[j][0];
                int index_1 = faces_index[j][i];
                int index_2 = faces_index[j][i + 1];
                flatten_render_buffer[unique_vertex_idx * 16] = vertex_map[index_0]->position.x();
                flatten_render_buffer[unique_vertex_idx * 16 + 1] = vertex_map[index_0]->position.y();
                flatten_render_buffer[unique_vertex_idx * 16 + 2] = vertex_map[index_0]->position.z();

                flatten_render_buffer[unique_vertex_idx * 16 + 3] = face_map[j]->normal.x();
                flatten_render_buffer[unique_vertex_idx * 16 + 4] = face_map[j]->normal.y();
                flatten_render_buffer[unique_vertex_idx * 16 + 5] = face_map[j]->normal.z();
                unique_vertex_idx += 1;
                flatten_render_buffer[unique_vertex_idx * 16] = vertex_map[index_1]->position.x();
                flatten_render_buffer[unique_vertex_idx * 16 + 1] = vertex_map[index_1]->position.y();
                flatten_render_buffer[unique_vertex_idx * 16 + 2] = vertex_map[index_1]->position.z();

                flatten_render_buffer[unique_vertex_idx * 16 + 3] = face_map[j]->normal.x();
                flatten_render_buffer[unique_vertex_idx * 16 + 4] = face_map[j]->normal.y();
                flatten_render_buffer[unique_vertex_idx * 16 + 5] = face_map[j]->normal.z();
                unique_vertex_idx += 1;
                flatten_render_buffer[unique_vertex_idx * 16] = vertex_map[index_2]->position.x();
                flatten_render_buffer[unique_vertex_idx * 16 + 1] = vertex_map[index_2]->position.y();
                flatten_render_buffer[unique_vertex_idx * 16 + 2] = vertex_map[index_2]->position.z();

                flatten_render_buffer[unique_vertex_idx * 16 + 3] = face_map[j]->normal.x();
                flatten_render_buffer[unique_vertex_idx * 16 + 4] = face_map[j]->normal.y();
                flatten_render_buffer[unique_vertex_idx * 16 + 5] = face_map[j]->normal.z();
                unique_vertex_idx += 1;
            }
        }
    }
}

void MeshRenderPass::updateWholeMeshRenderInfo() {
    size_t max_vertex_index = mesh->maxVertexIndex();
    render_buffer.resize(max_vertex_index * 16, 0.0f);
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        render_buffer[i * 16] = vertex_map[i]->position.x();
        render_buffer[i * 16 + 1] = vertex_map[i]->position.y();
        render_buffer[i * 16 + 2] = vertex_map[i]->position.z();
        render_buffer[i * 16 + 3] = vertex_map[i]->normal.x();
        render_buffer[i * 16 + 4] = vertex_map[i]->normal.y();
        render_buffer[i * 16 + 5] = vertex_map[i]->normal.z();
        render_buffer[i * 16 + 6] = vertex_map[i]->tex.x();
        render_buffer[i * 16 + 7] = vertex_map[i]->tex.y();
        // weight
        int joint_size = it->second->skin.joints.size();
        render_buffer[i * 16 + 11] = joint_size ? it->second->skin.weights[0] : 0.25;
        render_buffer[i * 16 + 12] = joint_size ? it->second->skin.weights[1] : 0.25;
        render_buffer[i * 16 + 13] = joint_size ? it->second->skin.weights[2] : 0.25;
        render_buffer[i * 16 + 14] = joint_size ? it->second->skin.weights[3] : 0.25;
        // joint size
        render_buffer[i * 16 + 15] = (float)joint_size;
    }
    flatten_render_buffer.clear();
    int unique_vertex_idx = 0;
    std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
    std::vector<std::vector<int>> &faces_index = mesh->getFaceIndex();
    std::unordered_map<int, Geometry::HalfEdgeFace *> &face_map = mesh->getFaces();
    for (auto group = material_group.begin(); group != material_group.end(); ++group) {
        triangle_index_buffer[group->first].clear();
        triangle_index_flatten_buffer[group->first].clear();
        for (auto face_iter = group->second.face_index.begin(); face_iter != group->second.face_index.end();
             ++face_iter) {
            int j = *face_iter;
            int face_vertex_size = faces_index[j].size();
            for (int i = 1; i < face_vertex_size - 1; ++i) {
                int index_0 = faces_index[j][0];
                int index_1 = faces_index[j][i];
                int index_2 = faces_index[j][i + 1];
                triangle_index_buffer[group->first].emplace_back(index_0);
                triangle_index_buffer[group->first].emplace_back(index_1);
                triangle_index_buffer[group->first].emplace_back(index_2);
                flatten_render_buffer.emplace_back(vertex_map[index_0]->position.x());
                flatten_render_buffer.emplace_back(vertex_map[index_0]->position.y());
                flatten_render_buffer.emplace_back(vertex_map[index_0]->position.z());
                flatten_render_buffer.emplace_back(face_map[j]->normal.x());
                flatten_render_buffer.emplace_back(face_map[j]->normal.y());
                flatten_render_buffer.emplace_back(face_map[j]->normal.z());
                flatten_render_buffer.emplace_back(vertex_map[index_0]->tex.x());
                flatten_render_buffer.emplace_back(vertex_map[index_0]->tex.y());
                // La
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                // weight and joint number
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);

                flatten_render_buffer.emplace_back(vertex_map[index_1]->position.x());
                flatten_render_buffer.emplace_back(vertex_map[index_1]->position.y());
                flatten_render_buffer.emplace_back(vertex_map[index_1]->position.z());
                flatten_render_buffer.emplace_back(face_map[j]->normal.x());
                flatten_render_buffer.emplace_back(face_map[j]->normal.y());
                flatten_render_buffer.emplace_back(face_map[j]->normal.z());
                flatten_render_buffer.emplace_back(vertex_map[index_1]->tex.x());
                flatten_render_buffer.emplace_back(vertex_map[index_1]->tex.y());
                // La
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                // weight and joint number
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);

                flatten_render_buffer.emplace_back(vertex_map[index_2]->position.x());
                flatten_render_buffer.emplace_back(vertex_map[index_2]->position.y());
                flatten_render_buffer.emplace_back(vertex_map[index_2]->position.z());
                flatten_render_buffer.emplace_back(face_map[j]->normal.x());
                flatten_render_buffer.emplace_back(face_map[j]->normal.y());
                flatten_render_buffer.emplace_back(face_map[j]->normal.z());
                flatten_render_buffer.emplace_back(vertex_map[index_2]->tex.x());
                flatten_render_buffer.emplace_back(vertex_map[index_2]->tex.y());
                // La
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                // weight and joint number
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);
                flatten_render_buffer.emplace_back(0);

                triangle_index_flatten_buffer[group->first].emplace_back(unique_vertex_idx);
                triangle_index_flatten_buffer[group->first].emplace_back(unique_vertex_idx + 1);
                triangle_index_flatten_buffer[group->first].emplace_back(unique_vertex_idx + 2);

                unique_vertex_idx += 3;
            }
        }
    }
}

void MeshRenderPass::prepareRuntimeResource() {
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        // weight
        int joint_size = it->second->skin.joints.size();
        if (joint_size) {
            Eigen::Vector4f s_pos =
                Eigen::Vector4f(it->second->position.x(), it->second->position.y(), it->second->position.z(), 1.0);
            Eigen::Vector4f s_norm =
                Eigen::Vector4f(it->second->normal.x(), it->second->normal.y(), it->second->normal.z(), 1.0);
            Eigen::Matrix4f skinMatrix = Eigen::Matrix4f::Identity();
            for (int j = 0; j < joint_size; ++j) {
                skinMatrix += it->second->skin.weights[j] * it->second->skin.joints[j]->jointMatrix;
            }
            s_pos = skinMatrix * s_pos;
            // cout<<s_pos.x<<" "<<s_pos.y<<" "<<s_pos.z<<endl;
            // s_norm = skinMatrix * s_norm;
            render_buffer[i * 16] = s_pos.x();
            render_buffer[i * 16 + 1] = s_pos.y();
            render_buffer[i * 16 + 2] = s_pos.z();
            render_buffer[i * 16 + 3] = s_norm.x();
            render_buffer[i * 16 + 4] = s_norm.y();
            render_buffer[i * 16 + 5] = s_norm.z();
        }
    }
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
}

void MeshRenderPass::prepareFlattenRuntimeResource() {
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, flatten_render_buffer.size() * sizeof(GLfloat),
                                     flatten_render_buffer.data(), GL_STATIC_DRAW);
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
}

void MeshRenderPass::render(Scene *scene) {
    if (render_mode & ENABLE_VERTEX) {
        renderVertex(scene);
    }
    if (render_mode & ENABLE_EDGE) {
        renderEdge(scene);
    }
    if (render_mode & ENABLE_FACE) {
        render_face_func(scene);
    }
    if (render_mode & ENABLE_NORMAL) {
        renderNormal(scene);
    }
    if (render_mode & ENABLE_GEODESIC) {
        renderGeodesic(scene);
    }
}

void MeshRenderPass::renderFace(Scene *scene) {
    // return renderFlattenFace(scene);
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    for (auto &l : scene->getLight()) {
        std::unique_ptr<Light> &light = l.second;
        std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
        for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
            Shader &shader = mg->second.material->shader;
            shader.shaderBind();
            shader.SetUniformLocation(&mesh->transparency(), SCALAR_FLOAT, 1, "transparency");
            shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "depthMVP");
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, "shadowMap");

            Texture2D::bindTexture(GL_TEXTURE0 + shadow_map_sampler, GL_TEXTURE_2D, shadow_map);

            shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
            shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
            shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

            shader.SetUniformLocation(camera->position.data(), VECTOR3, 1, "cameraPos");
            shader.SetUniformLocation(light->position.data(), VECTOR3, 1, "lightPos");
            if (light->type == DIRECTIONAL_LIGHT) {
                DirectionalLight *dl = dynamic_cast<DirectionalLight *>(light.get());
                // shader.SetUniformLocation(camera->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(dl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1, "lightRadiance");
            } else if (light->type == POINT_LIGHT) {
                PointLight *pl = dynamic_cast<PointLight *>(light.get());
                shader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&pl->constant, SCALAR_FLOAT, 1, "constant");
                shader.SetUniformLocation(&pl->linear, SCALAR_FLOAT, 1, "linear");
                shader.SetUniformLocation(&pl->quadratic, SCALAR_FLOAT, 1, "quadratic");
            } else if (light->type == SPOT_LIGHT) {
                SpotLight *sl = dynamic_cast<SpotLight *>(light.get());
                shader.SetUniformLocation(sl->position.data(), VECTOR3, 1, "lightPos");
                shader.SetUniformLocation(sl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(sl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&sl->cutoff, SCALAR_FLOAT, 1, "cutoff");
                shader.SetUniformLocation(&sl->outer_cutoff, SCALAR_FLOAT, 1, "outer_cutoff");
                shader.SetUniformLocation(&sl->constant, SCALAR_FLOAT, 1, "constant");
                shader.SetUniformLocation(&sl->linear, SCALAR_FLOAT, 1, "linear");
                shader.SetUniformLocation(&sl->quadratic, SCALAR_FLOAT, 1, "quadratic");
            }
            shader.SetUniformLocation(&(light->type), SCALAR_INT, 1, "lightType");
            prepareRuntimeResource();
            shader.SetUniformLocation(&mg->second.material->type, SCALAR_INT, 1, "material_type");
            mg->second.material->loadUniformData();

            GLuint EBO;
            VernonOpenGLBackend.glGenBuffers(1, &EBO);
            VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                             triangle_index_buffer[mg->first].size() * sizeof(int),
                                             triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
            VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT,
                                               0);

            VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
            VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
            VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

            shader.shaderRelease();
        }
    }
}

void MeshRenderPass::renderFlattenFace(Scene *scene) {
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    for (auto &l : scene->getLight()) {
        std::unique_ptr<Light> &light = l.second;
        std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
        for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
            Shader &shader = mg->second.material->shader;
            shader.shaderBind();
            shader.SetUniformLocation(&mesh->transparency(), SCALAR_FLOAT, 1, "transparency");
            shader.SetUniformLocation(lightMVP.data(), MATRIX4x4, 1, "depthMVP");
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, "shadowMap");

            Texture2D::bindTexture(GL_TEXTURE0 + shadow_map_sampler, GL_TEXTURE_2D, shadow_map);

            shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
            shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
            shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

            shader.SetUniformLocation(camera->position.data(), VECTOR3, 1, "cameraPos");
            shader.SetUniformLocation(light->position.data(), VECTOR3, 1, "lightPos");
            if (light->type == DIRECTIONAL_LIGHT) {
                DirectionalLight *dl = dynamic_cast<DirectionalLight *>(light.get());
                // shader.SetUniformLocation(dl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(camera->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1, "lightRadiance");
            } else if (light->type == POINT_LIGHT) {
                PointLight *pl = dynamic_cast<PointLight *>(light.get());
                shader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&pl->constant, SCALAR_FLOAT, 1, "constant");
                shader.SetUniformLocation(&pl->linear, SCALAR_FLOAT, 1, "linear");
                shader.SetUniformLocation(&pl->quadratic, SCALAR_FLOAT, 1, "quadratic");
            } else if (light->type == SPOT_LIGHT) {
                SpotLight *sl = dynamic_cast<SpotLight *>(light.get());
                shader.SetUniformLocation(sl->position.data(), VECTOR3, 1, "lightPos");
                shader.SetUniformLocation(sl->direction.data(), VECTOR3, 1, "lightDir");
                shader.SetUniformLocation(sl->intensity.data(), VECTOR3, 1, "intensity");
                shader.SetUniformLocation(&sl->cutoff, SCALAR_FLOAT, 1, "cutoff");
                shader.SetUniformLocation(&sl->outer_cutoff, SCALAR_FLOAT, 1, "outer_cutoff");
                shader.SetUniformLocation(&sl->constant, SCALAR_FLOAT, 1, "constant");
                shader.SetUniformLocation(&sl->linear, SCALAR_FLOAT, 1, "linear");
                shader.SetUniformLocation(&sl->quadratic, SCALAR_FLOAT, 1, "quadratic");
            }
            shader.SetUniformLocation(&(light->type), SCALAR_INT, 1, "lightType");
            prepareFlattenRuntimeResource();
            shader.SetUniformLocation(&mg->second.material->type, SCALAR_INT, 1, "material_type");
            mg->second.material->loadUniformData();

            GLuint EBO;
            VernonOpenGLBackend.glGenBuffers(1, &EBO);
            VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                             triangle_index_flatten_buffer[mg->first].size() * sizeof(int),
                                             triangle_index_flatten_buffer[mg->first].data(), GL_STATIC_DRAW);
            VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_flatten_buffer[mg->first].size(),
                                               GL_UNSIGNED_INT, 0);

            VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
            VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
            VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

            shader.shaderRelease();
        }
    }
}

void MeshRenderPass::renderEdge(Scene *scene) {
    edge_shader.shaderBind();
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    edge_shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    edge_shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
    edge_shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");
    prepareRuntimeResource();
    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    std::vector<int> triangle_index;
    std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
    std::vector<std::vector<int>> &faces_index = mesh->getFaceIndex();
    for (auto comp = material_group.begin(); comp != material_group.end(); ++comp) {
        for (auto it = comp->second.face_index.begin(); it != comp->second.face_index.end(); ++it) {
            int j = *it;
            int poly_num = faces_index[j].size();
            for (int i = 0; i < poly_num; ++i) {
                triangle_index.emplace_back(faces_index[j][i]);
                triangle_index.emplace_back(faces_index[j][(i + 1) % poly_num]);
            }
        }
    }
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index.size() * sizeof(int),
                                     triangle_index.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINES, triangle_index.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    edge_shader.shaderRelease();
}

void MeshRenderPass::renderVertex(Scene *scene) {
    vertex_shader.shaderBind();
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    vertex_shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    vertex_shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
    vertex_shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");
    Eigen::Vector3f color(0.8f, 0.3f, 0.8f);
    vertex_shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");

    prepareRuntimeResource();
    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    std::vector<int> vertex_index;
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        vertex_index.emplace_back(it->first);
    }
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int), vertex_index.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_POINTS, vertex_index.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    vertex_shader.shaderRelease();
}

void MeshRenderPass::renderNormal(Scene *scene) {
    edge_shader.shaderBind();
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    edge_shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    edge_shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
    edge_shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

    unsigned int NVBO, NVAO;
    VernonOpenGLBackend.glGenVertexArrays(1, &NVAO);
    VernonOpenGLBackend.glGenBuffers(1, &NVBO);
    VernonOpenGLBackend.glBindVertexArray(NVAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, NVBO);
    std::vector<GLfloat> vertex_data;
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex_map = mesh->getVertices();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        vertex_data.emplace_back(it->second->position(0));
        vertex_data.emplace_back(it->second->position(1));
        vertex_data.emplace_back(it->second->position(2));
        vertex_data.emplace_back(it->second->position(0) + 0.1 * it->second->normal(0));
        vertex_data.emplace_back(it->second->position(1) + 0.1 * it->second->normal(1));
        vertex_data.emplace_back(it->second->position(2) + 0.1 * it->second->normal(2));
    }
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, vertex_data.size() * sizeof(GLfloat), vertex_data.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)(3 * sizeof(float)));
    VernonOpenGLBackend.glEnableVertexAttribArray(1);
    VernonOpenGLBackend.glDrawArrays(GL_LINES, 0, vertex_data.size() / 3);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &NVAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &NVBO);
    edge_shader.shaderRelease();
}

void MeshRenderPass::renderGeodesic(Scene *scene) {}

void MeshRenderPass::renderSilhouette(Scene *scene) {
    findSilhouette(scene);
    edge_shader.shaderBind();
    Camera *camera = scene->getCamera();
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    edge_shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    edge_shader.SetUniformLocation(model_mat.data(), MATRIX4x4, 1, "model");
    edge_shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");
    prepareRuntimeResource();
    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, silhouette.size() * sizeof(int), silhouette.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINES, silhouette.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    edge_shader.shaderRelease();
}

void MeshRenderPass::findSilhouette(Scene *scene) {
    silhouette.clear();
    std::unordered_map<DirectedEdge, Geometry::HalfEdgeEdge *, DirectedEdge::Hash> &half_edge_map =
        mesh->getHalfEdges();
    std::unordered_map<uint64_t, Geometry::MeshEdge *> &undirected_edge_map = mesh->getUndirectedEdges();
    for (auto it = undirected_edge_map.begin(); it != undirected_edge_map.end(); ++it) {
        std::pair<int, int> tmp_edge = Geometry::MeshEdge::getEdgeEndPoint(it->first);
        Geometry::HalfEdgeEdge *edge = half_edge_map[DirectedEdge(tmp_edge.first, tmp_edge.second)];
        Geometry::HalfEdgeFace *face1 = edge->face;
        Geometry::HalfEdgeFace *face2 = edge->pair->face;
        float sillhouette_val = 1.0;
        if (face1) {
            sillhouette_val *= face1->normal.dot(scene->getCamera()->direction);
        }
        if (face2) {
            sillhouette_val *= face2->normal.dot(scene->getCamera()->direction);
        }
        if (sillhouette_val <= 0) {
            silhouette.emplace_back(tmp_edge.first);
            silhouette.emplace_back(tmp_edge.second);
        }
    }
}

void MeshRenderPass::renderShadow() {
    prepareRuntimeResource();
    std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
    for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
        GLuint EBO;
        VernonOpenGLBackend.glGenBuffers(1, &EBO);
        VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer[mg->first].size() * sizeof(int),
                                         triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
        VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT, 0);
        VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    }
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
}

void MeshRenderPass::renderGbuffer() {
    Texture2D::bindTexture(GL_TEXTURE0, GL_TEXTURE_2D, shadow_map);
    prepareRuntimeResource();
    std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
    for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
        mg->second.material->diffuseTexture.bindTexture(GL_TEXTURE1);
        mg->second.material->normalTexture.bindTexture(GL_TEXTURE2);
        GLuint EBO;
        VernonOpenGLBackend.glGenBuffers(1, &EBO);
        VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer[mg->first].size() * sizeof(int),
                                         triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
        VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT, 0);
        VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    }
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
}

void MeshRenderPass::hightlightVertices(std::unordered_set<int> &v_id, const Eigen::Vector3f &color, Scene *scene) {
    vertex_hightlight_shader.shaderBind();
    Camera *camera = scene->getCamera();
    std::vector<int> vertex_id(v_id.size());
    int i = 0;
    for (auto &v : v_id) {
        vertex_id[i] = v;
        ++i;
    }
    Eigen::Vector3f rgb = color;
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    vertex_hightlight_shader.SetUniformLocation(camera->projection.data(), Render::MATRIX4x4, 1, "projection");
    vertex_hightlight_shader.SetUniformLocation(model_mat.data(), Render::MATRIX4x4, 1, "model");
    vertex_hightlight_shader.SetUniformLocation(camera->view.data(), Render::MATRIX4x4, 1, "view");
    vertex_hightlight_shader.SetUniformLocation((void *)color.data(), Render::VECTOR3, 1, "color");
    prepareRuntimeResource();

    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_id.size() * sizeof(int), vertex_id.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_POINTS, vertex_id.size(), GL_UNSIGNED_INT, 0);

    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

    vertex_hightlight_shader.shaderRelease();
}

void MeshRenderPass::hightlightEdges(std::unordered_set<uint64_t> &e_id, const Eigen::Vector3f &color, Scene *scene) {
    edge_hightlight_shader.shaderBind();
    Camera *camera = scene->getCamera();
    std::vector<int> edge_id;
    for (auto &e : e_id) {
        std::pair<int, int> id = Geometry::MeshEdge::getEdgeEndPoint(e);
        edge_id.emplace_back(id.first);
        edge_id.emplace_back(id.second);
    }
    Eigen::Vector3f rgb = color;
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    edge_hightlight_shader.SetUniformLocation(camera->projection.data(), Render::MATRIX4x4, 1, "projection");
    edge_hightlight_shader.SetUniformLocation(model_mat.data(), Render::MATRIX4x4, 1, "model");
    edge_hightlight_shader.SetUniformLocation(camera->view.data(), Render::MATRIX4x4, 1, "view");
    edge_hightlight_shader.SetUniformLocation((void *)color.data(), Render::VECTOR3, 1, "color");
    prepareRuntimeResource();
    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, edge_id.size() * sizeof(int), edge_id.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINES, edge_id.size(), GL_UNSIGNED_INT, 0);

    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    edge_hightlight_shader.shaderRelease();
}

void MeshRenderPass::hightlightFaces(std::unordered_set<int> &f_id, const Eigen::Vector3f &color, Scene *scene) {
    face_hightlight_shader.shaderBind();
    Camera *camera = scene->getCamera();
    std::vector<int> face_id;
    std::vector<std::vector<int>> &faces_index = mesh->getFaceIndex();
    for (auto &f : f_id) {
        int vertex_size = faces_index[f].size();
        for (int i = 1; i < vertex_size - 1; ++i) {
            face_id.emplace_back(faces_index[f][0]);
            face_id.emplace_back(faces_index[f][i]);
            face_id.emplace_back(faces_index[f][i + 1]);
        }
    }
    Eigen::Vector3f rgb = color;
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    face_hightlight_shader.SetUniformLocation(camera->projection.data(), Render::MATRIX4x4, 1, "projection");
    face_hightlight_shader.SetUniformLocation(model_mat.data(), Render::MATRIX4x4, 1, "model");
    face_hightlight_shader.SetUniformLocation(camera->view.data(), Render::MATRIX4x4, 1, "view");
    face_hightlight_shader.SetUniformLocation((void *)color.data(), Render::VECTOR3, 1, "color");
    prepareRuntimeResource();
    GLuint EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, face_id.size() * sizeof(int), face_id.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, face_id.size(), GL_UNSIGNED_INT, 0);

    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    face_hightlight_shader.shaderRelease();
}

ScreenSpaceReflectionPass::ScreenSpaceReflectionPass(const std::string_view &name, Geometry::PolygonMesh *mesh,
                                                     GBuffer gbuffer_, int mode)
    : MeshRenderPass(name, mesh, mode), gbuffer(gbuffer_) {
    std::string vert = vernon_base_dir + "shaders/ssr.vert";
    std::string frag = vernon_base_dir + "shaders/ssr.frag";
    shader.shaderInit(vert, frag);
}

void ScreenSpaceReflectionPass::renderFace(Scene *scene) {
    Camera *camera = scene->getCamera();
    for (auto &l : scene->getLight()) {
        std::unique_ptr<Light> &light = l.second;
        shader.shaderBind();
        Eigen::Matrix4f model = Eigen::Matrix4f::Identity();
        Eigen::Matrix4f lightMVP = model * light->getLightVPMatrix();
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
        shader.SetUniformLocation(&(light->type), SCALAR_INT, 1, "lightType");

        int diffuseMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&diffuseMap, SCALAR_INT, 1, "uGDiffuse");
        Texture2D::bindTexture(GL_TEXTURE0 + diffuseMap, GL_TEXTURE_2D, gbuffer.diffuseTextureID);

        int depthMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&depthMap, SCALAR_INT, 1, "uGDepth");
        Texture2D::bindTexture(GL_TEXTURE0 + depthMap, GL_TEXTURE_2D, gbuffer.depthTextureID);

        int normalMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&normalMap, SCALAR_INT, 1, "uGNormalWorld");
        Texture2D::bindTexture(GL_TEXTURE0 + normalMap, GL_TEXTURE_2D, gbuffer.normalTextureID);

        int shadowMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&shadowMap, SCALAR_INT, 1, "uGShadow");
        Texture2D::bindTexture(GL_TEXTURE0 + shadowMap, GL_TEXTURE_2D, gbuffer.shadowTextureID);

        int posMap = shader.allocateSamplerID();
        shader.SetUniformLocation(&posMap, SCALAR_INT, 1, "uGPosWorld");
        Texture2D::bindTexture(GL_TEXTURE0 + posMap, GL_TEXTURE_2D, gbuffer.posTextureID);

        prepareRuntimeResource();
        std::unordered_map<std::string, MaterialGroup> &material_group = mesh->getMaterialGroup();
        for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
            GLuint EBO;
            VernonOpenGLBackend.glGenBuffers(1, &EBO);
            VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                             triangle_index_buffer[mg->first].size() * sizeof(int),
                                             triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
            VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT,
                                               0);
            VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
        }
        VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
        VernonOpenGLBackend.glDeleteBuffers(1, &VBO);

        shader.shaderRelease();
    }
}

} // namespace Render
} // namespace Vernon
