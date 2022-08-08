#include "Scene.h"
#include <fstream>

using namespace std;
using namespace Eigen;

Vector3f ComputeNormal(Vector3f &p, vector<HalfEdgeEdge *> *edge_set) {
    Vector3f normal(0.0, 0.0, 0.0);
    int n = edge_set->size();
    if (n < 2)
        return normal;
    for (int i = n - 1; i >= 0; --i) {
        if (edge_set->at(i)->face != NULL) {
            Vector3f direction0 = edge_set->at(i)->vertex->position - p;
            Vector3f direction1 =
                edge_set->at(i)->prev->prev->vertex->position - p;
            Vector3f face_norm = direction0.cross(direction1);
            normal += face_norm;
            edge_set->at(i)->face->normal = face_norm.normalized();
        }
    }
    normal /= n;
    return normal.normalized();
}

void Mesh::getNormal(std::vector<Eigen::Vector3f> &normal_vector) {
    normal_vector.resize(max_vert_idx);
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        normal_vector[it->first] = it->second->normal;
    }
}

float voronoiAreaCompute(vector<HalfEdgeEdge *> *edge_set, Vector3f &p) {
    int n = edge_set->size();
    float A_mixed = 0.0f;
    for (int i = 0; i < n; ++i) {
        Vector3f c = edge_set->at(i)->vertex->position - p;
        Vector3f b = edge_set->at(i)->next->vertex->position - p;
        Vector3f a = edge_set->at(i)->next->vertex->position -
                     edge_set->at(i)->vertex->position;
        float S =
            sqrtf(c.lpNorm<2>() * b.lpNorm<2>() - c.dot(b) * c.dot(b)) / 2.0;
        float cot_B = a.dot(-c) / sqrtf(a.lpNorm<2>() * c.lpNorm<2>() -
                                        a.dot(-c) * a.dot(-c));
        float cot_C = -a.dot(-b) / sqrtf(a.lpNorm<2>() * b.lpNorm<2>() -
                                         (-a).dot(-b) * (-a).dot(-b));
        if (b.dot(c) < 0) {
            A_mixed += S / 2.0;
        } else {
            if (a.dot(-c) >= 0 && (-a).dot(-b) >= 0) {
                float A =
                    (c.lpNorm<2>() * cot_B + b.lpNorm<2>() * cot_C) / 8.0f;
                A_mixed += A;
            } else
                A_mixed += S / 4.0;
        }
    }
    return A_mixed;
}

Intersection Mesh::rayIntersect(Ray &ray) {
    Intersection intersect;
    intersect.t = numeric_limits<float>::max();
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        HalfEdgeEdge *edge = it->second->edge;
        Vector3f v0 = true_vertex_position[edge->vertex->vertex_id];
        Vector3f v1 = true_vertex_position[edge->next->vertex->vertex_id];
        Vector3f v2 = true_vertex_position[edge->next->next->vertex->vertex_id];
        Vector3f e1 = v1 - v0;
        Vector3f e2 = v2 - v0;
        Vector3f P = ray.direction.cross(e2);
        Vector3f T;
        float det = P.dot(e1);
        if (det > 0)
            T = ray.position - v0;
        else {
            T = v0 - ray.position;
            det = -det;
        }
        // cout<<"det = "<<det<<endl;
        //        if (det < 1e-4) {
        //            continue;
        //        }
        float u = T.dot(P);
        // cout<<"u = "<<u<<endl;
        if (u < 0.0 || u > det)
            continue;
        Vector3f Q = T.cross(e1);
        float v = ray.direction.dot(Q);
        // cout<<"v = "<<u<<endl;
        if (v < 0.0 || u + v > det)
            continue;
        float t = e2.dot(Q);
        t /= det;

        if (t < intersect.t && t > 0.01) {
            intersect.is_hit = true;
            intersect.t = t;
        }
    }
    return intersect;
}

void Mesh::initShader() {
    QString vert = "./shaders/default_vertex.vert";
    QString frag = "./shaders/default_vertex.frag";
    vertexShader.shaderInit(vert, frag);
    vert = "./shaders/default_edge.vert";
    frag = "./shaders/default_edge.frag";
    edgeShader.shaderInit(vert, frag);
    vert = "./shaders/default.vert";
    frag = "./shaders/default.frag";
    faceShader.shaderInit(vert, frag);
    vert = "./shaders/coordinate.vert";
    frag = "./shaders/coordinate.frag";
    coordShader.shaderInit(vert, frag);
    vert = "./shaders/ssr.vert";
    frag = "./shaders/ssr.frag";
    GlobalIllumionShader.shaderInit(vert, frag);
}

void Mesh::render_vertex() {
    vertexShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model = translation * rotation * scale;
    glm::mat4x4 view = viewers->getView();
    vertexShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    vertexShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    vertexShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    glm::vec3 red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(glm::value_ptr(red), VECTOR3, 1, "color");

    prepareForRender();
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    vector<int> vertex_index;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        vertex_index.emplace_back(it->first);
    }
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int),
                 vertex_index.data(), GL_STATIC_DRAW);
    glDrawElements(GL_POINTS, vertex_index.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    vertexShader.shaderRelease();
}

void Mesh::render_edge() {
    edgeShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model = translation * rotation * scale;
    glm::mat4x4 view = viewers->getView();
    edgeShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                  "projection");
    edgeShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1, "model");
    edgeShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    prepareForRender();
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    vector<int> triangle_index;
    if (component_map.size()) {
        for (auto comp = component_map.begin(); comp != component_map.end();
             ++comp) {
            for (size_t i = 0; i < comp->second.material_desc.size(); ++i) {
                int start = comp->second.material_desc[i].face_range.first;
                int end = comp->second.material_desc[i].face_range.second;
                string mtl_name = comp->second.material_desc[i].material_name;
                for (int j = start; j < end; ++j) {
                    if (face_map.find(j) != face_map.end()) {
                        size_t poly_num = faces_index[j].size();
                        if (poly_num == 3) {
                            triangle_index.emplace_back(faces_index[j][0]);
                            triangle_index.emplace_back(faces_index[j][1]);
                            triangle_index.emplace_back(faces_index[j][1]);
                            triangle_index.emplace_back(faces_index[j][2]);
                            triangle_index.emplace_back(faces_index[j][2]);
                            triangle_index.emplace_back(faces_index[j][0]);
                        } else {
                            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                         faces_index[j].size() * sizeof(int),
                                         faces_index[j].data(), GL_STATIC_DRAW);
                            glDrawElements(GL_LINE_LOOP, faces_index[j].size(),
                                           GL_UNSIGNED_INT, 0);
                        }
                    }
                }
            }
        }
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                     triangle_index.size() * sizeof(int), triangle_index.data(),
                     GL_STATIC_DRAW);
        glDrawElements(GL_LINES, triangle_index.size(), GL_UNSIGNED_INT, 0);
    }
    glDeleteBuffers(1, &EBO);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    edgeShader.shaderRelease();
}

void Mesh::render_normal() {
    edgeShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model = translation * rotation * scale;
    glm::mat4x4 view = viewers->getView();
    edgeShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                  "projection");
    edgeShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1, "model");
    edgeShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    unsigned int NVBO, NVAO;
    glGenVertexArrays(1, &NVAO);
    glGenBuffers(1, &NVBO);
    glBindVertexArray(NVAO);
    glBindBuffer(GL_ARRAY_BUFFER, NVBO);
    vector<GLfloat> vertex_data;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        vertex_data.emplace_back(it->second->position(0));
        vertex_data.emplace_back(it->second->position(1));
        vertex_data.emplace_back(it->second->position(2));
        vertex_data.emplace_back(it->second->position(0) +
                                 0.1 * it->second->normal(0));
        vertex_data.emplace_back(it->second->position(1) +
                                 0.1 * it->second->normal(1));
        vertex_data.emplace_back(it->second->position(2) +
                                 0.1 * it->second->normal(2));
    }
    glBufferData(GL_ARRAY_BUFFER, vertex_data.size() * sizeof(GLfloat),
                 vertex_data.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glDrawArrays(GL_LINES, 0, vertex_data.size() / 3);
    glDeleteVertexArrays(1, &NVAO);
    glDeleteBuffers(1, &NVBO);
    edgeShader.shaderRelease();
}

void Mesh::render_face() {
    Camera camera = viewers->getCamera();
    for (auto &light : viewers->getLight()) {
        if (!enableGlobalIllumination) {
            faceShader.shaderBind();
            // enable shadowmap
            faceShader.SetUniformLocation(glm::value_ptr(lightMVP), MATRIX4x4,
                                          1, "depthMVP");
            int shadowMap = 0;
            faceShader.SetUniformLocation(&shadowMap, SCALE_INT, 1,
                                          "shadowMap");
            Texture tex;
            tex.bindTexture(GL_TEXTURE0, GL_TEXTURE_2D, depthTexture);

            glm::mat4x4 projection = viewers->getProjection();

            glm::mat4x4 view = viewers->getView();
            faceShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4,
                                          1, "projection");
            faceShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                          "model");
            faceShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1,
                                          "view");

            faceShader.SetUniformLocation(camera.position.data(), VECTOR3, 1,
                                          "cameraPos");
            faceShader.SetUniformLocation(light->position.data(), VECTOR3, 1,
                                          "lightPos");
            if (light->type == DIRECTIONAL_LIGHT) {
                DirectionalLight *dl =
                    dynamic_cast<DirectionalLight *>(light.get());
                faceShader.SetUniformLocation(dl->direction.data(), VECTOR3, 1,
                                              "lightDir");
                faceShader.SetUniformLocation(dl->radiance.data(), VECTOR3, 1,
                                              "lightRadiance");
            } else if (light->type == POINT_LIGHT) {
                PointLight *pl = dynamic_cast<PointLight *>(light.get());
                faceShader.SetUniformLocation(pl->intensity.data(), VECTOR3, 1,
                                              "intensity");
            }
            faceShader.SetUniformLocation(&(light->type), SCALE_INT, 1,
                                          "lightType");

            int albedoMap = 1;
            faceShader.SetUniformLocation(&albedoMap, SCALE_INT, 1,
                                          "albedoMap");

            int normalMap = 2;
            faceShader.SetUniformLocation(&normalMap, SCALE_INT, 1,
                                          "normalMap");

            int emissiveMap = 3;
            faceShader.SetUniformLocation(&emissiveMap, SCALE_INT, 1,
                                          "emissiveMap");
            int occlusionMap = 4;
            faceShader.SetUniformLocation(&occlusionMap, SCALE_INT, 1,
                                          "occlusionMap");
            int EmuMap = 5;
            faceShader.SetUniformLocation(&EmuMap, SCALE_INT, 1, "EmuMap");
            int EavgMap = 6;
            faceShader.SetUniformLocation(&EavgMap, SCALE_INT, 1, "EavgMap");

            prepareForRender();
            unsigned int EBO;
            glGenBuffers(1, &EBO);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            vector<int> triangle_index;
            if (component_map.size()) {
                for (auto comp = component_map.begin();
                     comp != component_map.end(); ++comp) {
                    for (size_t i = 0; i < comp->second.material_desc.size();
                         ++i) {
                        int start =
                            comp->second.material_desc[i].face_range.first;
                        int end =
                            comp->second.material_desc[i].face_range.second;
                        string mtl_name =
                            comp->second.material_desc[i].material_name;
                        if (materials.find(mtl_name) != materials.end()) {

                            faceShader.SetUniformLocation(
                                materials[mtl_name]->ka.data(), VECTOR3, 1,
                                "ka");
                            faceShader.SetUniformLocation(
                                materials[mtl_name]->kd.data(), VECTOR3, 1,
                                "kd");
                            faceShader.SetUniformLocation(
                                materials[mtl_name]->ks.data(), VECTOR3, 1,
                                "ks");
                            faceShader.SetUniformLocation(
                                &materials[mtl_name]->metallic, SCALE_FLOAT, 1,
                                "metallic");
                            faceShader.SetUniformLocation(
                                &materials[mtl_name]->roughness, SCALE_FLOAT, 1,
                                "roughness");
                            faceShader.SetUniformLocation(
                                &materials[mtl_name]->strength, SCALE_FLOAT, 1,
                                "strength");
                            faceShader.SetUniformLocation(
                                &materials[mtl_name]->emissive_factor, VECTOR3,
                                1, "emissive_factor");
                            faceShader.SetUniformLocation(
                                &materials[mtl_name]->base_color_factor,
                                VECTOR4, 1, "base_color_factor");
                            tex.bindTexture(
                                GL_TEXTURE1, GL_TEXTURE_2D,
                                materials[mtl_name]->diffuseTextureId);
                            tex.bindTexture(GL_TEXTURE2, GL_TEXTURE_2D,
                                            materials[mtl_name]->normTextureId);
                            tex.bindTexture(
                                GL_TEXTURE3, GL_TEXTURE_2D,
                                materials[mtl_name]->emissiveTextureId);
                            tex.bindTexture(
                                GL_TEXTURE4, GL_TEXTURE_2D,
                                materials[mtl_name]->occlusionTextureId);
                            tex.bindTexture(GL_TEXTURE5, GL_TEXTURE_2D,
                                            materials[mtl_name]->EmuTextureId);
                            tex.bindTexture(GL_TEXTURE6, GL_TEXTURE_2D,
                                            materials[mtl_name]->EavgTextureId);
                        }

                        glBufferData(
                            GL_ELEMENT_ARRAY_BUFFER,
                            triangle_index_buffer[comp->first][mtl_name]
                                    .size() *
                                sizeof(int),
                            triangle_index_buffer[comp->first][mtl_name].data(),
                            GL_STATIC_DRAW);
                        glDrawElements(
                            GL_TRIANGLES,
                            triangle_index_buffer[comp->first][mtl_name].size(),
                            GL_UNSIGNED_INT, 0);

                        for (size_t k = 0;
                             k < non_triangle_face_index[comp->first][mtl_name]
                                     .size();
                             ++k) {
                            // cout<<"polygon"<<endl;
                            int idx = non_triangle_face_index[comp->first]
                                                             [mtl_name][k];
                            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                         faces_index[idx].size() * sizeof(int),
                                         faces_index[idx].data(),
                                         GL_STATIC_DRAW);
                            glDrawElements(GL_TRIANGLE_FAN,
                                           faces_index[idx].size(),
                                           GL_UNSIGNED_INT, 0);
                        }
                    }
                }
            }
            glDeleteVertexArrays(1, &VAO);
            glDeleteBuffers(1, &VBO);
            glDeleteBuffers(1, &EBO);
            faceShader.shaderRelease();
        } else {
            GlobalIllumionShader.shaderBind();
            GlobalIllumionShader.SetUniformLocation(glm::value_ptr(lightMVP),
                                                    MATRIX4x4, 1, "lightMVP");

            glm::mat4x4 projection = viewers->getProjection();

            glm::mat4x4 view = viewers->getView();
            GlobalIllumionShader.SetUniformLocation(glm::value_ptr(projection),
                                                    MATRIX4x4, 1, "projection");
            GlobalIllumionShader.SetUniformLocation(glm::value_ptr(model),
                                                    MATRIX4x4, 1, "model");
            GlobalIllumionShader.SetUniformLocation(glm::value_ptr(view),
                                                    MATRIX4x4, 1, "view");

            GlobalIllumionShader.SetUniformLocation(camera.position.data(),
                                                    VECTOR3, 1, "uCameraPos");
            GlobalIllumionShader.SetUniformLocation(light->position.data(),
                                                    VECTOR3, 1, "lightPos");
            if (light->type == DIRECTIONAL_LIGHT) {
                DirectionalLight *dl =
                    dynamic_cast<DirectionalLight *>(light.get());
                GlobalIllumionShader.SetUniformLocation(
                    dl->direction.data(), VECTOR3, 1, "uLightDir");
                GlobalIllumionShader.SetUniformLocation(
                    dl->radiance.data(), VECTOR3, 1, "uLightRadiance");
            } else if (light->type == POINT_LIGHT) {
                PointLight *pl = dynamic_cast<PointLight *>(light.get());
                GlobalIllumionShader.SetUniformLocation(
                    pl->intensity.data(), VECTOR3, 1, "intensity");
            }
            GlobalIllumionShader.SetUniformLocation(&(light->type), SCALE_INT,
                                                    1, "lightType");
            int diffuseMap = 0;
            GlobalIllumionShader.SetUniformLocation(&diffuseMap, SCALE_INT, 1,
                                                    "uGDiffuse");
            Texture tex;
            tex.bindTexture(GL_TEXTURE0, GL_TEXTURE_2D,
                            gBuffer.diffuseTextureID);

            int depthMap = 1;
            GlobalIllumionShader.SetUniformLocation(&depthMap, SCALE_INT, 1,
                                                    "uGDepth");
            tex.bindTexture(GL_TEXTURE1, GL_TEXTURE_2D, gBuffer.depthTextureID);
            int normalMap = 2;
            GlobalIllumionShader.SetUniformLocation(&normalMap, SCALE_INT, 1,
                                                    "uGNormalWorld");
            tex.bindTexture(GL_TEXTURE2, GL_TEXTURE_2D,
                            gBuffer.normalTextureID);
            int shadowMap = 3;
            GlobalIllumionShader.SetUniformLocation(&shadowMap, SCALE_INT, 1,
                                                    "uGShadow");
            tex.bindTexture(GL_TEXTURE3, GL_TEXTURE_2D,
                            gBuffer.shadowTextureID);

            int posMap = 4;
            GlobalIllumionShader.SetUniformLocation(&posMap, SCALE_INT, 1,
                                                    "uGPosWorld");
            tex.bindTexture(GL_TEXTURE4, GL_TEXTURE_2D, gBuffer.posTextureID);
            //    cout<<gBuffer.diffuseTextureID<<" "<<gBuffer.depthTextureID<<"
            //    "<<gBuffer.normalTextureID<<" "<<
            //          gBuffer.shadowTextureID<<"
            //          "<<gBuffer.posTextureID<<endl;

            prepareForRender();
            unsigned int EBO;
            glGenBuffers(1, &EBO);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
            vector<int> triangle_index;
            if (component_map.size()) {
                for (auto comp = component_map.begin();
                     comp != component_map.end(); ++comp) {
                    for (size_t i = 0; i < comp->second.material_desc.size();
                         ++i) {
                        int start =
                            comp->second.material_desc[i].face_range.first;
                        int end =
                            comp->second.material_desc[i].face_range.second;
                        string mtl_name =
                            comp->second.material_desc[i].material_name;
                        glBufferData(
                            GL_ELEMENT_ARRAY_BUFFER,
                            triangle_index_buffer[comp->first][mtl_name]
                                    .size() *
                                sizeof(int),
                            triangle_index_buffer[comp->first][mtl_name].data(),
                            GL_STATIC_DRAW);
                        glDrawElements(
                            GL_TRIANGLES,
                            triangle_index_buffer[comp->first][mtl_name].size(),
                            GL_UNSIGNED_INT, 0);
                        for (size_t k = 0;
                             k < non_triangle_face_index[comp->first][mtl_name]
                                     .size();
                             ++k) {
                            int idx = non_triangle_face_index[comp->first]
                                                             [mtl_name][k];
                            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                         faces_index[idx].size() * sizeof(int),
                                         faces_index[idx].data(),
                                         GL_STATIC_DRAW);
                            glDrawElements(GL_TRIANGLE_FAN,
                                           faces_index[idx].size(),
                                           GL_UNSIGNED_INT, 0);
                        }
                    }
                }
            }
            glDeleteVertexArrays(1, &VAO);
            glDeleteBuffers(1, &VBO);
            glDeleteBuffers(1, &EBO);
            GlobalIllumionShader.shaderRelease();
        }
    }
}

void Mesh::prepareForRender() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        // weight
        int joint_size = it->second->skin.joints.size();
        if (joint_size) {
            glm::vec4 s_pos =
                glm::vec4(it->second->position.x(), it->second->position.y(),
                          it->second->position.z(), 1.0);
            glm::vec4 s_norm =
                glm::vec4(it->second->normal.x(), it->second->normal.y(),
                          it->second->normal.z(), 1.0);
            glm::mat4 skinMatrix(0.0);
            for (int j = 0; j < joint_size; ++j) {
                skinMatrix += it->second->skin.weights[j] *
                              it->second->skin.joints[j]->jointMatrix;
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
    glBufferData(GL_ARRAY_BUFFER, render_buffer.size() * sizeof(GLfloat),
                 render_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(3, 3, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)(8 * sizeof(float)));
    glEnableVertexAttribArray(3);
    // weight
    glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)(11 * sizeof(float)));
    glEnableVertexAttribArray(4);
    // joint size
    glVertexAttribPointer(5, 1, GL_FLOAT, GL_FALSE, 16 * sizeof(float),
                          (void *)(15 * sizeof(float)));
    glEnableVertexAttribArray(5);
}

void Mesh::applyMaterial(Vector3f &ambient, Vector3f &diffuse,
                         Vector3f &specular, PhysicalTraits trait,
                         BoundBoxType box_type, Object *obj) {
    material->ka = ambient;
    material->kd = diffuse;
    material->ks = specular;
    if (material->sim_elem)
        delete material->sim_elem;
    switch (trait) {
    case RIGID_BODY:
        material->sim_elem = new RigidBody(obj);
        break;
    case CLOTH:
        material->sim_elem = new Cloth(obj);
        break;
    case ELASTIC_BODY:
        material->sim_elem = new ElasticBody(obj);
        break;
    case FLUID:
        material->sim_elem = new Fluid(obj);
        break;
    default:
        cerr << "invalid material" << endl;
        break;
    }
    material->sim_elem->box_type = box_type;
}

void Mesh::resetMaterial() {
    material->ka = Vector3f(0.005, 0.005, 0.005);
    material->kd = Vector3f(0.5, 0.5, 0.5);
    material->ks = Vector3f(0.7937, 0.7937, 0.7937);
    if (material->sim_elem)
        delete material->sim_elem;
}

void Mesh::getFaces() {
    size_t n = face_map.size();
    faces_index.resize(n);
    for (auto face_it = face_map.begin(); face_it != face_map.end();
         ++face_it) {
        vector<int> vert_index;
        HalfEdgeFace *face = face_it->second;
        HalfEdgeEdge *edge = face->edge;
        do {
            vert_index.emplace_back(edge->vertex->vertex_id);
            edge = edge->next;
        } while (edge != face->edge);
        faces_index[face_it->first] = vert_index;
    }
}

void Mesh::render_coordinate() {
    coordShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model = translation * rotation * scale;
    glm::mat4x4 view = viewers->getView();
    coordShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                   "projection");
    coordShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                   "model");
    coordShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    unsigned int NVBO, NVAO;
    glGenVertexArrays(1, &NVAO);
    glGenBuffers(1, &NVBO);
    glBindVertexArray(NVAO);
    glBindBuffer(GL_ARRAY_BUFFER, NVBO);
    vector<GLfloat> vertex_data;
    for (int i = 0; i < 3; ++i) {
        Vector3f tmp_vertex = centriod;
        Vector3f vert_normal(Vector3f::Zero());
        if (i == 0)
            tmp_vertex.x() += 0.1;
        else if (i == 1)
            tmp_vertex.y() += 0.1;
        else
            tmp_vertex.z() += 0.1;
        vert_normal[i] = 1.0f;
        vertex_data.emplace_back(centriod.x());
        vertex_data.emplace_back(centriod.y());
        vertex_data.emplace_back(centriod.z());
        vertex_data.emplace_back(vert_normal.x());
        vertex_data.emplace_back(vert_normal.y());
        vertex_data.emplace_back(vert_normal.z());
        vertex_data.emplace_back(tmp_vertex.x());
        vertex_data.emplace_back(tmp_vertex.y());
        vertex_data.emplace_back(tmp_vertex.z());
        vertex_data.emplace_back(vert_normal.x());
        vertex_data.emplace_back(vert_normal.y());
        vertex_data.emplace_back(vert_normal.z());
    }
    glBufferData(GL_ARRAY_BUFFER, vertex_data.size() * sizeof(GLfloat),
                 vertex_data.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          (void *)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glDrawArrays(GL_LINES, 0, vertex_data.size() / 6);
    glDeleteVertexArrays(1, &NVAO);
    glDeleteBuffers(1, &NVBO);
    coordShader.shaderRelease();
}

void Mesh::render(int renderMode) {
    // render_coordinate();
    if (renderMode & FACES_MODE)
        render_face();
    if (renderMode & EDGES_MODE) {
        render_edge();
        // render_normal();
    }
    if (renderMode & VERTEX_MODE)
        render_vertex();
}

void Mesh::getShadowMap() {
    prepareForRender();
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    vector<int> triangle_index;
    if (component_map.size()) {
        for (auto comp = component_map.begin(); comp != component_map.end();
             ++comp) {
            for (size_t i = 0; i < comp->second.material_desc.size(); ++i) {
                int start = comp->second.material_desc[i].face_range.first;
                int end = comp->second.material_desc[i].face_range.second;
                string mtl_name = comp->second.material_desc[i].material_name;
                // cout<<"triangle
                // size="<<triangle_index_buffer[comp->first][mtl_name].size()<<endl;
                glBufferData(
                    GL_ELEMENT_ARRAY_BUFFER,
                    triangle_index_buffer[comp->first][mtl_name].size() *
                        sizeof(int),
                    triangle_index_buffer[comp->first][mtl_name].data(),
                    GL_STATIC_DRAW);
                glDrawElements(
                    GL_TRIANGLES,
                    triangle_index_buffer[comp->first][mtl_name].size(),
                    GL_UNSIGNED_INT, 0);
                // cout<<"non triangle
                // size="<<non_triangle_face_index[comp->first][mtl_name].size()<<endl;
                for (size_t k = 0;
                     k < non_triangle_face_index[comp->first][mtl_name].size();
                     ++k) {
                    int idx = non_triangle_face_index[comp->first][mtl_name][k];
                    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                 faces_index[idx].size() * sizeof(int),
                                 faces_index[idx].data(), GL_STATIC_DRAW);
                    glDrawElements(GL_TRIANGLE_FAN, faces_index[idx].size(),
                                   GL_UNSIGNED_INT, 0);
                }
            }
        }
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
}

void Mesh::getGBuffers() {
    Texture tex;
    tex.bindTexture(GL_TEXTURE0, GL_TEXTURE_2D, depthTexture);

    prepareForRender();
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    vector<int> triangle_index;
    if (component_map.size()) {
        for (auto comp = component_map.begin(); comp != component_map.end();
             ++comp) {
            for (size_t i = 0; i < comp->second.material_desc.size(); ++i) {
                int start = comp->second.material_desc[i].face_range.first;
                int end = comp->second.material_desc[i].face_range.second;
                string mtl_name = comp->second.material_desc[i].material_name;
                if (materials.find(mtl_name) != materials.end()) {
                    if (materials[mtl_name]->diffuseTextureId != 0) {
                        tex.bindTexture(GL_TEXTURE1, GL_TEXTURE_2D,
                                        materials[mtl_name]->diffuseTextureId);
                    }
                    if (materials[mtl_name]->normTextureId != 0) {
                        tex.bindTexture(GL_TEXTURE2, GL_TEXTURE_2D,
                                        materials[mtl_name]->normTextureId);
                    }
                }
                glBufferData(
                    GL_ELEMENT_ARRAY_BUFFER,
                    triangle_index_buffer[comp->first][mtl_name].size() *
                        sizeof(int),
                    triangle_index_buffer[comp->first][mtl_name].data(),
                    GL_STATIC_DRAW);
                glDrawElements(
                    GL_TRIANGLES,
                    triangle_index_buffer[comp->first][mtl_name].size(),
                    GL_UNSIGNED_INT, 0);
                for (size_t k = 0;
                     k < non_triangle_face_index[comp->first][mtl_name].size();
                     ++k) {
                    int idx = non_triangle_face_index[comp->first][mtl_name][k];
                    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                 faces_index[idx].size() * sizeof(int),
                                 faces_index[idx].data(), GL_STATIC_DRAW);
                    glDrawElements(GL_TRIANGLE_FAN, faces_index[idx].size(),
                                   GL_UNSIGNED_INT, 0);
                }
            }
        }
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
}

vector<int> &Mesh::getAdjacentVertex(int u, int v) {
    vector<int> *adjacent_vert = new vector<int>();
    unordered_set<int> outer_edge;
    if (vertex_map.find(v) == vertex_map.end())
        cout << "not exist" << endl;
    vector<HalfEdgeEdge *> *edge_set1 = getAllAdjacentEdge(u);
    // cout<<"exist1="<<u<<", "<<v<<endl;
    vector<HalfEdgeEdge *> *edge_set2 = getAllAdjacentEdge(v);
    // cout<<"exist2="<<v<<endl;
    for (size_t i = 0; i < edge_set1->size(); ++i) {
        int vertex_id = edge_set1->at(i)->vertex->vertex_id;
        if (vertex_id != v) {
            outer_edge.insert(vertex_id);
            adjacent_vert->emplace_back(vertex_id);
        }
    }
    for (size_t i = 0; i < edge_set2->size(); ++i) {
        int vertex_id = edge_set2->at(i)->vertex->vertex_id;
        if (outer_edge.find(vertex_id) == outer_edge.end() && vertex_id != u) {
            outer_edge.insert(vertex_id);
            adjacent_vert->emplace_back(vertex_id);
        }
    }
    delete edge_set1;
    delete edge_set2;
    return *adjacent_vert;
}

void Mesh::materialParser(string &mtl_dir, string &mtl_filename) {
    string mtlFilePath = mtl_dir + mtl_filename;
    fstream mtl(mtlFilePath);
    if (!mtl.is_open()) {
        cerr << "mtl file " << mtlFilePath << " open fail" << endl;
        return;
    }
    string line;
    Material *m = NULL;
    string name;
    while (getline(mtl, line)) {
        string value;
        stringstream ss(line);
        if (ss >> value) {
            if (value == "newmtl") {
                if (m) {
                    materials[name] = m;
                }
                ss >> value;
                name = value;
                m = new Material();
            }
            if (value == "Ns") {
                ss >> value;
                m->Ns = stof(value);
            }
            if (value == "Ni") {
                ss >> value;
                m->Ni = stof(value);
            }
            if (value == "Ka") {
                int i = 0;
                while (ss >> value) {
                    m->ka(i++) = stof(value);
                }
            }
            if (value == "Kd") {
                int i = 0;
                while (ss >> value) {
                    m->kd(i++) = stof(value);
                }
            }
            if (value == "Ks") {
                int i = 0;
                while (ss >> value) {
                    m->ks(i++) = stof(value);
                }
            }
            if (value == "Ke") {
                int i = 0;
                while (ss >> value) {
                    m->ke(i++) = stof(value);
                }
            }
            if (value == "d") {
                ss >> value;
                m->d = stof(value);
            }
            if (value == "illum") {
                ss >> value;
                m->illum = stoi(value);
            }
            if (value == "map_Kd") {
                ss >> value;
                m->map_Kd = mtl_dir + value;
                Texture tex;
                m->diffuseTextureId = tex.loadTexture(m->map_Kd);
                // cout<<m->diffuseTextureId<<endl;
            }
        }
    }
    if (m) {
        materials[name] = m;
    }
    //    for(auto m = materials.begin(); m != materials.end(); ++m) {
    //        cout<<"meterial name:" << m->first<<endl;
    //        cout<<"map_kd" << m->second->map_Kd << endl;
    //    }
    mtl.close();
}

void Mesh::loadObjectFile(const std::string &objFilePath) {
    ifstream file(objFilePath);
    if (!file.is_open()) {
        cerr << "object file " << objFilePath << " open failed" << endl;
        return;
    }
    int normal_idx = 0;
    int texture_idx = 0;
    string line;
    vector<Vector3f> normals;
    vector<Vector2f> textures;
    int prev_vertex_idx = 0;
    string current_component_name = "MetaDefaultComponent";
    string current_material_name = "MetaDefaultMaterial";
    int start_smooth_face_idx = 0;
    int start_usemtl_face_idx = 0;
    string start_smooth_component_name;
    string start_material_component_name;
    int current_smooth = 0;
    Component current_component;
    while (getline(file, line)) {
        string value;
        stringstream ss(line);
        if (ss >> value) {
            if (value == "v") {
                Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                HalfEdgeVertex *vert = new HalfEdgeVertex(max_vert_idx, point);
                vertex_map[max_vert_idx++] = vert;
                uv_map.position.emplace_back(point);
            } else if (value == "vn") {
                Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                normals.emplace_back(point);
                normal_idx++;
                // vertex_map[normal_idx++]->normal = point;
            } else if (value == "vt") {
                Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                Vector2f tex(i);
                for (int k = 0; k < i; ++k) {
                    tex(k) = point(k);
                }
                textures.emplace_back(tex);
                texture_idx++;
                // vertex_map[texture_idx++]->tex = tex;
                uv_map.texture.emplace_back(tex);
            } else if (value == "f") {
                vector<int> idx;
                while (ss >> value) {
                    string strs = value + "/";
                    size_t pos = strs.find("/");
                    vector<string> res;
                    while (pos != strs.npos) {
                        string temp = strs.substr(0, pos);
                        res.emplace_back(temp);
                        // split str
                        strs = strs.substr(pos + 1, strs.size());
                        pos = strs.find("/");
                    }
                    string v_idx;
                    string vt_idx;
                    string vn_idx;
                    if (res.size() == 1)
                        v_idx = res[0];
                    else if (res.size() == 2) {
                        v_idx = res[0];
                        vt_idx = res[1];
                        vertex_map[stoi(v_idx) - 1]->tex =
                            textures[stoi(vt_idx) - 1];
                    } else if (res.size() == 3) {
                        v_idx = res[0];
                        vt_idx = res[1];
                        vn_idx = res[2];
                        vertex_map[stoi(v_idx) - 1]->tex =
                            textures[stoi(vt_idx) - 1];
                        vertex_map[stoi(v_idx) - 1]->normal =
                            normals[stoi(vn_idx) - 1];
                    }
                    idx.emplace_back(stoi(v_idx) - 1);
                }
                addFace(max_face_idx++, idx);
            } else if (value == "#") {
                continue;
            } else if (value == "usemtl") {
                ss >> value;
                if (max_face_idx) {
                    MaterialDescriptor md;
                    md.face_range = {start_usemtl_face_idx, max_face_idx};
                    md.material_name = current_material_name;
                    component_map[start_material_component_name]
                        .material_desc.emplace_back(md);
                }
                current_material_name = value;
                start_usemtl_face_idx = max_face_idx;
                start_material_component_name = current_component_name;
                // cout<<"usemtl="<<current_material_name <<", "<<
                // max_face_idx<<endl;
            } else if (value == "s") {
                ss >> value;
                if (max_face_idx) {
                    SmoothDescriptor sd;
                    sd.face_range = {start_smooth_face_idx, max_face_idx};
                    sd.smooth = current_smooth;
                    component_map[start_smooth_component_name]
                        .smooth_desc.emplace_back(sd);
                }
                if (value != "off") {
                    current_smooth = stoi(value);
                } else
                    current_smooth = 0;
                start_smooth_face_idx = max_face_idx;
                start_smooth_component_name = current_component_name;
                // cout<<"smooth="<<current_smooth << ", " <<max_face_idx<<endl;
            } else if (value == "mtllib") {
                ss >> value;
                string mtl_dir;
                string::size_type pos = objFilePath.find_last_of('/');
                if (pos != string::npos) {
                    mtl_dir += objFilePath.substr(0, pos + 1);
                }
                materialParser(mtl_dir, value);
            } else if (value == "o") {
                ss >> value;
                if (max_vert_idx) {
                    component_map[current_component_name].vertex_range =
                        pair<int, int>(prev_vertex_idx, max_vert_idx);
                    // current_component.reset();
                }
                current_component_name = value;
                prev_vertex_idx = max_vert_idx;
            } else {
                cerr << "keyword " << value << " do not support yet" << endl;
                continue;
            }
        }
    }
    if (!start_smooth_component_name.size() &&
        !start_material_component_name.size()) {
        start_smooth_component_name = current_component_name;
        start_material_component_name = current_component_name;
    } else if (!start_smooth_component_name.size())
        start_smooth_component_name = start_material_component_name;
    else if (!start_material_component_name.size())
        start_material_component_name = start_smooth_component_name;
    if (max_face_idx) {
        SmoothDescriptor sd;
        sd.face_range = {start_smooth_face_idx, max_face_idx};
        sd.smooth = current_smooth;
        component_map[start_smooth_component_name].smooth_desc.emplace_back(sd);
        MaterialDescriptor md;
        md.face_range = {start_usemtl_face_idx, max_face_idx};
        md.material_name = current_material_name;
        component_map[start_material_component_name].material_desc.emplace_back(
            md);
    }
    if (max_vert_idx) {
        component_map[current_component_name].vertex_range =
            pair<int, int>(prev_vertex_idx, max_vert_idx);
    }
    materials["MetaDefaultMaterial"] = material;
    //    for(auto c = component_map.begin(); c != component_map.end(); ++c) {
    //        cout<< "componet: " << c->first<<endl;
    //        for(auto m = c->second.material_desc.begin(); m !=
    //        c->second.material_desc.end(); ++m) {
    //            cout<< "\tmaterial:" << m->material_name<<endl;
    //            cout<<"\t\t" << m->face_range.first << ", "
    //            <<m->face_range.second << endl;
    //        }
    //        for(auto s = c->second.smooth_desc.begin(); s !=
    //        c->second.smooth_desc.end(); ++s) {
    //            cout<< "\tsmooth:" << s->smooth<<endl;
    //            cout<<"\t\t" << s->face_range.first << ", "
    //            <<s->face_range.second << endl;
    //        }
    //        cout<<endl;
    //    }
    file.close();
    meshFinalized();
    // ComputeVertexNormal();
    //    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
    //        int i = it->first;
    //        updateErrorMap(i, getAllAdjacentEdge(i));
    //    }
    //    for (auto it = edge_map.begin(); it != edge_map.end(); ++it) {
    //        int u = it->first.first;
    //        int v = it->first.second;
    //        EdgePair edgePair(u, v);
    //        if (edge_pair.find(edgePair) == edge_pair.end()) {
    //            updateEdgePair(edgePair);
    //            edge_pair.insert(edgePair);
    //            vector<int> adjacent_vert = getAdjacentVertex(u, v);
    //            quadric_error.insert({edgePair, adjacent_vert});
    //            //
    //            cout<<"u="<<edgePair.u<<",v="<<edgePair.v<<",error="<<edgePair.error<<endl;
    //        }
    //    }
}

void Mesh::buildHierachyBoundBox() {
    true_vertex_position.resize(max_vert_idx, Vector3f::Zero());
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        glm::vec4 tmp_vertex(it->second->position(0), it->second->position(1),
                             it->second->position(2), 1.0);
        tmp_vertex = model * tmp_vertex;
        true_vertex_position[it->first] =
            Vector3f(tmp_vertex.x, tmp_vertex.y, tmp_vertex.z);
        min_x = tmp_vertex.x < min_x ? tmp_vertex.x : min_x;
        min_y = tmp_vertex.y < min_y ? tmp_vertex.y : min_y;
        min_z = tmp_vertex.z < min_z ? tmp_vertex.z : min_z;

        max_x = tmp_vertex.x > max_x ? tmp_vertex.x : max_x;
        max_y = tmp_vertex.y > max_y ? tmp_vertex.y : max_y;
        max_z = tmp_vertex.z > max_z ? tmp_vertex.z : max_z;
    }
    topBoundBox.buildBox(min_x, min_y, min_z, max_x, max_y, max_z);

    // BoundBoxHierarchy.buildHierarchy(all_points, face_index);
}

void generateGrid(size_t x, size_t y, size_t z, float grid_len, Grid &grids) {
    grids.v[0] =
        Vector3f(x * grid_len - 2.0f, y * grid_len - 2.0f, z * grid_len - 2.0f);
    grids.v[1] =
        Vector3f(grids.v[0](0) + grid_len, grids.v[0](1), grids.v[0](2));
    grids.v[2] =
        Vector3f(grids.v[1](0), grids.v[1](1), grids.v[1](2) + grid_len);
    grids.v[3] =
        Vector3f(grids.v[0](0), grids.v[0](1), grids.v[0](2) + grid_len);

    grids.v[4] =
        Vector3f(grids.v[0](0), grids.v[0](1) + grid_len, grids.v[0](2));
    grids.v[5] =
        Vector3f(grids.v[4](0) + grid_len, grids.v[4](1), grids.v[4](2));
    grids.v[6] =
        Vector3f(grids.v[5](0), grids.v[5](1), grids.v[5](2) + grid_len);
    grids.v[7] =
        Vector3f(grids.v[4](0), grids.v[4](1), grids.v[4](2) + grid_len);
}

void generateGrids(BoundBox &bb, ImplicitSurface *surface, float grid_len,
                   vector<Grid> &grids) {
    Vector3f min_vert = bb.minVertex;
    Vector3f max_vert = bb.maxVertex;
    float truncation = 0.16;
    unordered_set<Vector3i, Vector3iHash> grid_set;
    for (float i = min_vert.x(); i <= max_vert.x(); i += grid_len) {
        for (float j = min_vert.y(); j <= max_vert.y(); j += grid_len) {
            for (float k = min_vert.z(); k <= max_vert.z(); k += grid_len) {
                size_t x_index = (size_t)((i + 2.0f) / grid_len);
                size_t y_index = (size_t)((j + 2.0f) / grid_len);
                size_t z_index = (size_t)((k + 2.0f) / grid_len);
                Vector3i index(x_index, y_index, z_index);
                if (grid_set.find(index) == grid_set.end()) {
                    Grid grid;
                    float min_sdf = numeric_limits<float>::max();
                    float max_sdf = numeric_limits<float>::min();
                    bool same_sign = true;
                    bool start_sign = true;
                    bool valid = true;
                    generateGrid(x_index, y_index, z_index, grid_len, grid);
                    for (int c = 0; c < 8; ++c) {
                        float sdf = surface->compute(grid.v[c]);
                        if (isnan(sdf)) {
                            valid = false;
                            break;
                        }
                        if (c == 0 && sdf < 0)
                            start_sign = false;
                        if (c > 0 && ((sdf > 0) != start_sign))
                            same_sign = false;
                        if (min_sdf > fabs(sdf))
                            min_sdf = fabs(sdf);
                        if (max_sdf < fabs(sdf))
                            max_sdf = fabs(sdf);
                    }

                    if (valid && (min_sdf < truncation || !same_sign)) {
                        grids.emplace_back(grid);
                    }
                }
            }
        }
    }
}

void DownSample(vector<Vector3f> &points, vector<Vector3f> &normals,
                float grid_len) {
    unordered_map<Vector3i, pair<int, int>, Vector3iHash> grid_set;
    vector<Vector3f> old_points = points;
    vector<Vector3f> old_normals = normals;
    int new_size = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        size_t x_index = (size_t)((points[i](0) + 2.0f) / grid_len);
        size_t y_index = (size_t)((points[i](1) + 2.0f) / grid_len);
        size_t z_index = (size_t)((points[i](2) + 2.0f) / grid_len);
        Vector3i index(x_index, y_index, z_index);
        if (grid_set.find(index) == grid_set.end()) {
            Grid grid;
            generateGrid(x_index, y_index, z_index, grid_len, grid);
            grid_set[index] = pair<int, int>(i, 1);
            ++new_size;
        } else {
            old_points[grid_set[index].first] += old_points[i];
            old_normals[grid_set[index].first] += old_normals[i];
            ++grid_set[index].second;
        }
    }
    points.resize(new_size);
    normals.resize(new_size);
    int k = 0;
    for (auto it = grid_set.begin(); it != grid_set.end(); ++it) {
        int i = it->second.first;
        int n = it->second.second;
        points[k] = old_points[i] / n;
        normals[k] = old_normals[i] / n;
        ++k;
    }
}

size_t getNearestNodeID(Vector3f &v, vector<Vector3f> &points,
                        vector<Vector3f> &normals) {
    float minDist = numeric_limits<float>::max();
    size_t index = 0;
    for (size_t i = 0; i < normals.size(); ++i) {
        float dist = (v - points[i]).lpNorm<1>();
        if (dist < minDist) {
            minDist = dist;
            index = i;
        }
    }
    return index;
    // return (v - points[index]).dot(normals[index]);
}

void Mesh::reconstruct_mesh(const string &pointsCloudFilePath) {
    ifstream file(pointsCloudFilePath);
    if (!file.is_open()) {
        cerr << "object file " << pointsCloudFilePath << " open failed" << endl;
        return;
    }
    string line;
    vector<Vector3f> points;
    while (getline(file, line)) {
        string value;
        stringstream ss(line);
        if (ss >> value) {
            if (value == "v") {
                Vector3f point;
                int i = 0;
                while (ss >> value) {
                    point(i++) = stof(value);
                }
                points.emplace_back(point);
            }
        }
    }
    file.close();
    KdTree kd_tree(points);
    BoundBox bb(points);
    Graph g;
    float eps = 0.05f;
    int Nbhd = 10;
    float radius = 0.5f;
    int idx = 0;
    float max_z = numeric_limits<float>::min();
    size_t n = points.size();
    // int mode = Biharmonic;
    int mode = Triharmonic;
    vector<Vector3f> normals(n, Vector3f::Zero());
    vector<Vector3f> centers(n, Vector3f::Zero());
    vector<vector<int> *> vertex_index(n);
    for (size_t k = 0; k < n; ++k) {
        if (points[k](2) > max_z) {
            max_z = points[k](2);
            idx = k;
        }
        vector<int> *vertex_set = kd_tree.kNN(radius, Nbhd, points[k]);
        // vector<int> *vertex_set = kd_tree.verify(radius, Nbhd, points,
        // points[k]);
        vertex_index[k] = vertex_set;
        Vector3f center(Vector3f::Zero());
        for (size_t i = 0; i < vertex_set->size(); ++i) {
            int id = vertex_set->at(i);
            center += points[id];
        }
        center /= vertex_set->size();
        centers[k] = center;
        Matrix3f cv(Matrix3f::Zero());
        for (size_t i = 0; i < vertex_set->size(); ++i) {
            int id = vertex_set->at(i);
            Vector3f tmp = points[id] - center;
            cv += tmp * tmp.transpose();
        }
        JacobiSVD<MatrixXf> svd(cv, Eigen::ComputeThinU | Eigen::ComputeThinV);
        auto U = svd.matrixU();
        auto singular_values = svd.singularValues();

        Vector3f normal = U.block<3, 1>(0, 2);
        // std::cout<<U<<std::endl;
        normal.normalize();
        normals[k] = normal;
        // delete vertex_set;
    }
    cout << "EMST begin: " << n << endl;
    g.EMST(points);
    cout << "Generate dense graph: " << g.adjacent_table.size() << endl;
    for (int i = 0; i < n; ++i) {
        for (auto it = g.adjacent_table[i].begin();
             it != g.adjacent_table[i].end(); ++it) {
            float cost = 1.0f - abs(normals[it->first].dot(normals[i]));
            g.updateCost(it->first, i, cost);
        }
    }
    for (size_t k = 0; k < n; ++k) {
        vector<int> *vertex_set = vertex_index[k];
        for (size_t i = 0; i < vertex_set->size(); ++i) {
            int id = vertex_set->at(i);
            if (id != k) {
                float cost = 1.0f - abs(normals[k].dot(normals[id]));
                EdgeNode e0(k, id, cost);
                EdgeNode e1(id, k, cost);
                g.addEdge(e0);
                g.addEdge(e1);
            }
        }
        delete vertex_set;
    }
    cout << "MST begin" << endl;
    Graph *MSTGraph = g.MST(idx);

    if (normals[idx](2) < 0.0f) {
        cout << "here" << endl;
        normals[idx] = -normals[idx];
    }
    vector<bool> visited(n, false);
    MSTGraph->depthFirstTraverse(idx, normals, visited);
    float grid_len = 0.075;
    // DownSample(points, normals, grid_len);
    SDFSurface *surface = new SDFSurface(points, normals);
    cout << "mc start" << endl;
    vector<Grid> grids;
    generateGrids(bb, surface, grid_len, grids);
    for (size_t j = 0; j < grids.size(); ++j)
        generateImplicitSurface(surface, 0.0f, grids[j]);
    // ComputeVertexNormal();
    meshFinalized();
    //    for(int i = 0; i<points.size();++i){
    //        addVertex(i, points[i]);
    //        vertex_map[i]->normal = normals[i];
    //    }
    // RBF
    //    n = points.size();
    //    vector<float> fi;
    //    for(size_t i = 0; i < n; ++i){
    //        Vector3f pos_node = points[i] + eps * normals[i];
    //        //float sdf = getNearestNodeSdf(pos_node, points, normals);
    //        if(getNearestNodeID(pos_node, points, normals) == i){
    //            points.emplace_back(pos_node);
    //            fi.emplace_back(eps);
    //        }
    //    }
    //    for(size_t i = 0; i < n; ++i){
    //        Vector3f neg_node = points[i] - eps * normals[i];
    //        //float sdf = getNearestNodeSdf(neg_node, points, normals);
    //        if(getNearestNodeID(neg_node, points, normals) == i){
    //            points.emplace_back(neg_node);
    //            fi.emplace_back(-eps);
    //        }
    //    }
    //    size_t N = points.size();
    //    VectorXf d(N + 4);
    //    for(size_t i = 0;  i < N + 4; ++i){
    //        if(i < n || i >= N)
    //            d(i) = 0;
    //        else{
    //            int index = i - n;
    //            d(i) = fi[index];
    //        }
    //    }

    //    double stiffness = 0.0;
    //    double denoise = 8.0 * N * PI * stiffness;
    //    MatrixXf B(N + 4, N + 4);
    //    for(size_t i = 0; i < N + 4; ++i){
    //        for(size_t j = i; j < N + 4; ++j){
    //            if(i < N && j < N){
    //                float r = (points[i] - points[j]).lpNorm<1>();
    //                //cout<<r<<endl;
    //                B(i,j) = RBFfunction(mode, r);
    //                if(i == j)
    //                    B(i,j) -= denoise;
    //            }else if(i < N && j >= N){
    //                if(j == N)
    //                    B(i, j) = 1;
    //                else
    //                    B(i, j) = points[i](j - N - 1);
    //            }else
    //                B(i, j) = 0;
    //            if(i != j)
    //                B(j, i) = B(i, j);
    //        }
    //    }
    //    VectorXf lambda_c = B.fullPivHouseholderQr().solve(d);
    //    RBFSurface *surface = new RBFSurface(mode, lambda_c, points, normals);
    //    cout<<"mc start"<<endl;
    //    vector<Grid> grids;
    //    generateGrids(bb, surface, grid_len, grids);
    //    for(size_t j = 0; j < grids.size(); ++j)
    //        generateImplicitSurface(surface, 0.0f, grids[j]);
    //    ComputeVertexNormal();
    // VectorXf lambda_c = B.bdcSvd(Eigen::ComputeThinU |
    // Eigen::ComputeThinV).solve(d);
    //    for(size_t i = 0; i <  n; ++i){
    //        size_t x_index = (size_t)((points[i](0) + 2.0f)/0.1f);
    //        size_t y_index = (size_t)((points[i](1) + 2.0f)/0.1f);
    //        size_t z_index = (size_t)((points[i](2) + 2.0f)/0.1f);
    //        vector<Grid> grids;
    //        generateGrids(x_index, y_index, z_index, grids);
    //        for(size_t j = 0; j < grids.size(); ++j)
    //            generateImplicitSurface(surface, 0.0f, grids[j]);
    //        ComputeVertexNormal();
    //    }
}

void Mesh::generateImplicitSurface(ImplicitSurface *surface) {
    MarchingCubes *mc = new MarchingCubes(5);
    vector<OctreeNode *> *nodeList = mc->octree->getLeefNode();
    int vertex_idx = 0;
    int face_idx = 0;
    map<Vector3f, int, Vector3fCmp> v_map;

    for (size_t i = 0; i < nodeList->size(); ++i) {
        OctreeNode *node = nodeList->at(i);
        int cubeindex = 0;
        vector<Vector3f> v(8, Vector3f::Zero());
        v[0] = Vector3f(node->x_range.first, node->y_range.first,
                        node->z_range.first);
        v[1] = Vector3f(node->x_range.second, node->y_range.first,
                        node->z_range.first);
        v[2] = Vector3f(node->x_range.second, node->y_range.first,
                        node->z_range.second);
        v[3] = Vector3f(node->x_range.first, node->y_range.first,
                        node->z_range.second);
        v[4] = Vector3f(node->x_range.first, node->y_range.second,
                        node->z_range.first);
        v[5] = Vector3f(node->x_range.second, node->y_range.second,
                        node->z_range.first);
        v[6] = Vector3f(node->x_range.second, node->y_range.second,
                        node->z_range.second);
        v[7] = Vector3f(node->x_range.first, node->y_range.second,
                        node->z_range.second);
        if (surface->compute(v[0]) < 0)
            cubeindex |= 1;
        if (surface->compute(v[1]) < 0)
            cubeindex |= 2;
        if (surface->compute(v[2]) < 0)
            cubeindex |= 4;
        if (surface->compute(v[3]) < 0)
            cubeindex |= 8;
        if (surface->compute(v[4]) < 0)
            cubeindex |= 16;
        if (surface->compute(v[5]) < 0)
            cubeindex |= 32;
        if (surface->compute(v[6]) < 0)
            cubeindex |= 64;
        if (surface->compute(v[7]) < 0)
            cubeindex |= 128;
        /* Cube is entirely in/out of the surface */
        if (mc->edgeTable[cubeindex] == 0)
            continue;

        /* Find the vertices where the surface intersects the cube */
        vector<Vector3f> vertlist(12, Vector3f::Zero());
        if (mc->edgeTable[cubeindex] & 1)
            vertlist[0] =
                v[0] - surface->compute(v[0]) * (v[1] - v[0]) /
                           (surface->compute(v[1]) - surface->compute(v[0]));
        if (mc->edgeTable[cubeindex] & 2)
            vertlist[1] =
                v[1] - surface->compute(v[1]) * (v[2] - v[1]) /
                           (surface->compute(v[2]) - surface->compute(v[1]));
        if (mc->edgeTable[cubeindex] & 4)
            vertlist[2] =
                v[2] - surface->compute(v[2]) * (v[3] - v[2]) /
                           (surface->compute(v[3]) - surface->compute(v[2]));
        if (mc->edgeTable[cubeindex] & 8)
            vertlist[3] =
                v[3] - surface->compute(v[3]) * (v[0] - v[3]) /
                           (surface->compute(v[0]) - surface->compute(v[3]));
        if (mc->edgeTable[cubeindex] & 16)
            vertlist[4] =
                v[4] - surface->compute(v[4]) * (v[5] - v[4]) /
                           (surface->compute(v[5]) - surface->compute(v[4]));
        if (mc->edgeTable[cubeindex] & 32)
            vertlist[5] =
                v[5] - surface->compute(v[5]) * (v[6] - v[5]) /
                           (surface->compute(v[6]) - surface->compute(v[5]));
        if (mc->edgeTable[cubeindex] & 64)
            vertlist[6] =
                v[6] - surface->compute(v[6]) * (v[7] - v[6]) /
                           (surface->compute(v[7]) - surface->compute(v[6]));
        if (mc->edgeTable[cubeindex] & 128)
            vertlist[7] =
                v[7] - surface->compute(v[7]) * (v[4] - v[7]) /
                           (surface->compute(v[4]) - surface->compute(v[7]));
        if (mc->edgeTable[cubeindex] & 256)
            vertlist[8] =
                v[0] - surface->compute(v[0]) * (v[4] - v[0]) /
                           (surface->compute(v[4]) - surface->compute(v[0]));
        if (mc->edgeTable[cubeindex] & 512)
            vertlist[9] =
                v[1] - surface->compute(v[1]) * (v[5] - v[1]) /
                           (surface->compute(v[5]) - surface->compute(v[1]));
        if (mc->edgeTable[cubeindex] & 1024)
            vertlist[10] =
                v[2] - surface->compute(v[2]) * (v[6] - v[2]) /
                           (surface->compute(v[6]) - surface->compute(v[2]));
        if (mc->edgeTable[cubeindex] & 2048)
            vertlist[11] =
                v[3] - surface->compute(v[3]) * (v[7] - v[3]) /
                           (surface->compute(v[7]) - surface->compute(v[3]));

        /* Create the triangle */
        for (int j = 0; mc->triTable[cubeindex][j] != -1; j += 3) {
            vector<int> vert_idx(3, 0);
            Vector3f p1 = vertlist[mc->triTable[cubeindex][j]];
            Vector3f p2 = vertlist[mc->triTable[cubeindex][j + 1]];
            Vector3f p3 = vertlist[mc->triTable[cubeindex][j + 2]];
            auto it1 = v_map.find(p1);
            if (it1 != v_map.end()) {
                vert_idx[0] = it1->second;
            } else {
                vert_idx[0] = vertex_idx++;
                v_map.insert({p1, vert_idx[0]});
                addVertex(vert_idx[0], p1);
            }
            auto it2 = v_map.find(p2);
            if (it2 != v_map.end()) {
                vert_idx[1] = it2->second;
            } else {
                vert_idx[1] = vertex_idx++;
                v_map.insert({p2, vert_idx[1]});
                addVertex(vert_idx[1], p2);
            }
            auto it3 = v_map.find(p3);
            if (it3 != v_map.end()) {
                vert_idx[2] = it3->second;
            } else {
                vert_idx[2] = vertex_idx++;
                v_map.insert({p3, vert_idx[2]});
                addVertex(vert_idx[2], p3);
            }
            unordered_set<int> vert_set;
            vert_set.insert(vert_idx[0]);
            vert_set.insert(vert_idx[1]);
            vert_set.insert(vert_idx[2]);
            if (vert_set.size() == 3)
                addFace(face_idx++, vert_idx);
        }
    }
    max_vert_idx = vertex_idx;
    // ComputeVertexNormal();
    meshFinalized();
    delete mc;
}

void Mesh::generateImplicitSurface(ImplicitSurface *surface, float iso,
                                   Grid &grid) {
    MarchingCubes *mc = new MarchingCubes();
    int cubeindex = 0;
    vector<Vector3f> v(8, Vector3f::Zero());
    for (int i = 0; i < 8; ++i) {
        v[i] = grid.v[i];
    }
    if (surface->compute(v[0]) < iso)
        cubeindex |= 1;
    if (surface->compute(v[1]) < iso)
        cubeindex |= 2;
    if (surface->compute(v[2]) < iso)
        cubeindex |= 4;
    if (surface->compute(v[3]) < iso)
        cubeindex |= 8;
    if (surface->compute(v[4]) < iso)
        cubeindex |= 16;
    if (surface->compute(v[5]) < iso)
        cubeindex |= 32;
    if (surface->compute(v[6]) < iso)
        cubeindex |= 64;
    if (surface->compute(v[7]) < iso)
        cubeindex |= 128;
    /* Cube is entirely in/out of the surface */
    if (mc->edgeTable[cubeindex] == 0)
        return;

    /* Find the vertices where the surface intersects the cube */
    vector<Vector3f> vertlist(12, Vector3f::Zero());
    if (mc->edgeTable[cubeindex] & 1)
        vertlist[0] =
            v[0] + (iso - surface->compute(v[0])) * (v[1] - v[0]) /
                       (surface->compute(v[1]) - surface->compute(v[0]));
    if (mc->edgeTable[cubeindex] & 2)
        vertlist[1] =
            v[1] + (iso - surface->compute(v[1])) * (v[2] - v[1]) /
                       (surface->compute(v[2]) - surface->compute(v[1]));
    if (mc->edgeTable[cubeindex] & 4)
        vertlist[2] =
            v[2] + (iso - surface->compute(v[2])) * (v[3] - v[2]) /
                       (surface->compute(v[3]) - surface->compute(v[2]));
    if (mc->edgeTable[cubeindex] & 8)
        vertlist[3] =
            v[3] + (iso - surface->compute(v[3])) * (v[0] - v[3]) /
                       (surface->compute(v[0]) - surface->compute(v[3]));
    if (mc->edgeTable[cubeindex] & 16)
        vertlist[4] =
            v[4] + (iso - surface->compute(v[4])) * (v[5] - v[4]) /
                       (surface->compute(v[5]) - surface->compute(v[4]));
    if (mc->edgeTable[cubeindex] & 32)
        vertlist[5] =
            v[5] + (iso - surface->compute(v[5])) * (v[6] - v[5]) /
                       (surface->compute(v[6]) - surface->compute(v[5]));
    if (mc->edgeTable[cubeindex] & 64)
        vertlist[6] =
            v[6] + (iso - surface->compute(v[6])) * (v[7] - v[6]) /
                       (surface->compute(v[7]) - surface->compute(v[6]));
    if (mc->edgeTable[cubeindex] & 128)
        vertlist[7] =
            v[7] + (iso - surface->compute(v[7])) * (v[4] - v[7]) /
                       (surface->compute(v[4]) - surface->compute(v[7]));
    if (mc->edgeTable[cubeindex] & 256)
        vertlist[8] =
            v[0] + (iso - surface->compute(v[0])) * (v[4] - v[0]) /
                       (surface->compute(v[4]) - surface->compute(v[0]));
    if (mc->edgeTable[cubeindex] & 512)
        vertlist[9] =
            v[1] + (iso - surface->compute(v[1])) * (v[5] - v[1]) /
                       (surface->compute(v[5]) - surface->compute(v[1]));
    if (mc->edgeTable[cubeindex] & 1024)
        vertlist[10] =
            v[2] + (iso - surface->compute(v[2])) * (v[6] - v[2]) /
                       (surface->compute(v[6]) - surface->compute(v[2]));
    if (mc->edgeTable[cubeindex] & 2048)
        vertlist[11] =
            v[3] + (iso - surface->compute(v[3])) * (v[7] - v[3]) /
                       (surface->compute(v[7]) - surface->compute(v[3]));

    /* Create the triangle */
    for (int j = 0; mc->triTable[cubeindex][j] != -1; j += 3) {
        vector<int> vert_idx;
        vert_idx.emplace_back(max_vert_idx);
        vert_idx.emplace_back(max_vert_idx + 1);
        vert_idx.emplace_back(max_vert_idx + 2);
        addVertex(max_vert_idx, vertlist[mc->triTable[cubeindex][j]]);
        addVertex(max_vert_idx + 1, vertlist[mc->triTable[cubeindex][j + 1]]);
        addVertex(max_vert_idx + 2, vertlist[mc->triTable[cubeindex][j + 2]]);
        addFace(max_face_idx++, vert_idx);
        max_vert_idx += 3;
    }
    delete mc;
}

void Mesh::generateShpere() {
    SphereSurface *sphere_surface = new SphereSurface(0.6);
    generateImplicitSurface(sphere_surface);
    delete sphere_surface;
}

vector<HalfEdgeEdge *> *Mesh::getAllAdjacentEdge(int index) {
    HalfEdgeVertex *vertex = vertex_map[index];
    HalfEdgeEdge *edge = vertex->edge;
    vector<HalfEdgeEdge *> *edge_set = new vector<HalfEdgeEdge *>();
    if (!edge)
        return edge_set;
    do {
        //        if(edge->pair == NULL){
        //            cout<<"need fix"<<endl;
        //            fixEdge(edge, index);
        //        }
        // cout<<"loop"<<endl;
        edge = edge->pair->next;
        edge_set->emplace_back(edge);
    } while (edge != vertex->edge);
    return edge_set;
}

void Mesh::MeanCurvature(int mode) {
    switch (mode) {
    case LaplaceBeltrami:
        LaplaceBeltramiCompute();
    case GaussBonnet:
        GaussBonnetCompute();
    default:
        cerr << "unknown mode" << endl;
        break;
    }
}

std::unique_ptr<std::vector<HalfEdgeEdge *>> Mesh::getAdjacentEdge(int index) {
    HalfEdgeVertex *vertex = vertex_map[index];
    HalfEdgeEdge *edge = vertex->edge;
    unique_ptr<vector<HalfEdgeEdge *>> edge_set(new vector<HalfEdgeEdge *>());
    if (!edge)
        return edge_set;
    do {
        edge = edge->pair->next;
        edge_set->emplace_back(edge);
    } while (edge != vertex->edge);
    return edge_set;
}

std::unique_ptr<std::vector<HalfEdgeFace *>> Mesh::getAdjacentFace(int index) {
    unique_ptr<vector<HalfEdgeEdge *>> edge_set = getAdjacentEdge(index);
    int n = edge_set->size();
    unique_ptr<vector<HalfEdgeFace *>> face_set(new vector<HalfEdgeFace *>());
    for (int i = 0; i < n; ++i) {
        if (edge_set->at(i)->face) {
            face_set->emplace_back(edge_set->at(i)->face);
        }
    }
    return face_set;
}

void Mesh::reset() {
    delete material;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it)
        delete it->second;
    for (auto it = edge_map.begin(); it != edge_map.end(); ++it)
        delete it->second;
    for (auto it = face_map.begin(); it != face_map.end(); ++it)
        delete it->second;
    vertex_map.clear();
    edge_map.clear();
    face_map.clear();
    cout << "reset end" << endl;
}

void Mesh::deepCopyWithMesh(const Mesh &mesh) {
    reset();
    Eigen::Vector3f ka(0.005, 0.005, 0.005);
    Eigen::Vector3f kd(0.5, 0.5, 0.5);
    Eigen::Vector3f ks(0.7937, 0.7937, 0.7937);
    material = new Material(ka, kd, ks);
    for (auto it = mesh.vertex_map.begin(); it != mesh.vertex_map.end(); ++it) {
        addVertex(it->first, it->second->position);
    }
    for (auto it = mesh.face_map.begin(); it != mesh.face_map.end(); ++it) {
        vector<int> face_index;
        HalfEdgeEdge *edge = it->second->edge;
        HalfEdgeEdge *tmp = edge;
        do {
            face_index.emplace_back(tmp->vertex->vertex_id);
            tmp = tmp->next;
        } while (tmp != edge);
        addFace(it->first, face_index);
    }
    materials = mesh.materials;
    for (auto &m : materials) {
        m.second = material;
    }
    component_map = mesh.component_map;
    error_map = mesh.error_map;
    edge_pair = mesh.edge_pair;
    quadric_error = mesh.quadric_error;

    render_buffer = mesh.render_buffer;
    uniform_buffer = mesh.uniform_buffer;
    triangle_index_buffer = mesh.triangle_index_buffer;
    non_triangle_face_index = mesh.non_triangle_face_index;
    faces_index = mesh.faces_index;
    topBoundBox = mesh.topBoundBox;
    centriod = mesh.centriod;
}

void Mesh::CatmullClarkSubdivision() {
    unordered_map<int, Vector3f> face_point;
    unordered_map<int, int> face_point_index;
    map<pair<int, int>, Vector3f> edge_point;
    map<pair<int, int>, int> edge_point_index;
    unordered_map<int, Vector3f> new_vertex_point;
    // cout<<"face point"<<endl;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        HalfEdgeFace *face = it->second;
        int vertex_num = 0;
        Vector3f point(Vector3f::Zero());
        HalfEdgeEdge *edge = face->edge;
        HalfEdgeEdge *tmp = edge;
        do {
            point += tmp->vertex->position;
            tmp = tmp->next;
            ++vertex_num;
        } while (tmp != edge);
        point /= vertex_num;
        face_point[it->first] = point;
        face_point_index[it->first] = max_vert_idx++;
    }
    // cout<<"edge point"<<endl;
    for (auto it = edge_map.begin(); it != edge_map.end(); ++it) {
        HalfEdgeEdge *edge = it->second;
        Vector3f point = edge->pair->vertex->position + edge->vertex->position;
        if (edge_point.find(it->first) != edge_point.end()) {
            continue;
        }
        if (edge->face == NULL || edge->pair->face == NULL) {
            // cout<<"2"<<endl;
            point /= 2.0;
        } else {
            // cout<<"3"<<endl;
            point += face_point[edge->face->face_id] +
                     face_point[edge->pair->face->face_id];
            point /= 4.0;
        }
        edge_point[it->first] = point;
        edge_point_index[it->first] = max_vert_idx++;
        pair<int, int> edge_pair(it->first.second, it->first.first);
        edge_point[edge_pair] = point;
        edge_point_index[edge_pair] = edge_point_index[it->first];
    }
    // cout<<"new vertex point"<<endl;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        if (it->second->isBoundary) {
            unique_ptr<vector<HalfEdgeEdge *>> edge_set =
                getAdjacentEdge(index);
            int degree = edge_set->size();
            if (degree < 2)
                new_vertex_point[index] = it->second->position;
            else {
                Vector3f v0;
                Vector3f v1;
                int boundry_num = 0;
                for (int i = 0; i < degree; ++i) {
                    if (edge_set->at(i)->vertex->isBoundary) {
                        if (boundry_num == 0)
                            v0 = edge_set->at(i)->vertex->position;
                        else if (boundry_num == 1) {
                            v1 = edge_set->at(i)->vertex->position;
                            break;
                        }
                        ++boundry_num;
                    }
                }
                new_vertex_point[index] =
                    3 * it->second->position / 4 + (v0 + v1) / 8;
            }

        } else {
            unique_ptr<vector<HalfEdgeEdge *>> edge_set =
                getAdjacentEdge(index);
            unique_ptr<vector<HalfEdgeFace *>> face_set =
                getAdjacentFace(index);
            int degree = std::min(edge_set->size(), face_set->size());
            // face_points avergae
            Vector3f F(Vector3f::Zero());
            // edge_points average
            Vector3f R(Vector3f::Zero());
            for (int i = 0; i < degree; ++i) {
                F += face_point[face_set->at(i)->face_id];
            }
            F /= degree;
            for (int i = 0; i < degree; ++i) {
                pair<int, int> edge_pair(
                    edge_set->at(i)->vertex->vertex_id,
                    edge_set->at(i)->pair->vertex->vertex_id);
                R += edge_point[edge_pair];
            }
            R /= degree;
            new_vertex_point[index] =
                (F + 2 * R + (degree - 3) * it->second->position) / degree;
        }
    }
    // cout<<"subdivsion start"<<endl;
    Mesh subdivision_mesh;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        subdivision_mesh.addVertex(index, new_vertex_point[index]);
    }
    int face_idx = 0;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int index = it->first;
        subdivision_mesh.addVertex(face_point_index[index], face_point[index]);
        HalfEdgeEdge *edge = it->second->edge;
        HalfEdgeEdge *tmp = edge;
        // cout<<"first add"<<endl;
        do {
            pair<int, int> endpoint(tmp->vertex->vertex_id,
                                    tmp->pair->vertex->vertex_id);
            subdivision_mesh.addVertex(edge_point_index[endpoint],
                                       edge_point[endpoint]);
            tmp = tmp->next;
        } while (tmp != edge);
        vector<int> edges_vector(4, 0);
        edges_vector[0] = face_point_index[index];
        // cout<<"second add"<<endl;
        do {
            pair<int, int> endpoint(tmp->vertex->vertex_id,
                                    tmp->pair->vertex->vertex_id);
            edges_vector[1] = edge_point_index[endpoint];
            edges_vector[2] = tmp->vertex->vertex_id;
            tmp = tmp->next;
            endpoint = pair<int, int>(tmp->vertex->vertex_id,
                                      tmp->pair->vertex->vertex_id);
            edges_vector[3] = edge_point_index[endpoint];
            subdivision_mesh.addFace(face_idx++, edges_vector);
        } while (tmp != edge);
    }
    // cout<<"finalize"<<endl;
    subdivision_mesh.meshFinalized();
    deepCopyWithMesh(subdivision_mesh);
}

void Mesh::LoopSubdivision() {
    // if(non_triangle_face_index.size())
    //    CatmullClarkSubdivision();
    map<pair<int, int>, Vector3f> edge_point;
    map<pair<int, int>, int> edge_point_index;
    unordered_map<int, Vector3f> new_vertex_point;
    // cout<<"face point"<<endl;
    for (auto it = edge_map.begin(); it != edge_map.end(); ++it) {
        HalfEdgeEdge *edge = it->second;
        Vector3f point = edge->pair->vertex->position + edge->vertex->position;
        if (edge_point.find(it->first) != edge_point.end()) {
            continue;
        }
        if (edge->face == NULL || edge->pair->face == NULL) {
            // cout<<"2"<<endl;
            point /= 2.0;
        } else {
            // cout<<"3"<<endl;
            point = 3.0 * point / 8.0;
            Vector3f cross_point = (edge->next->vertex->position +
                                    edge->pair->next->vertex->position) /
                                   8.0;
            point += cross_point;
        }
        edge_point[it->first] = point;
        edge_point_index[it->first] = max_vert_idx++;
        pair<int, int> edge_pair(it->first.second, it->first.first);
        edge_point[edge_pair] = point;
        edge_point_index[edge_pair] = edge_point_index[it->first];
    }
    // cout<<"new vertex point"<<endl;
    float an = 5.0 / 8.0;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        unique_ptr<vector<HalfEdgeEdge *>> edge_set = getAdjacentEdge(index);
        int degree = edge_set->size();
        Vector3f F(Vector3f::Zero());
        for (int i = 0; i < degree; ++i) {
            F += edge_set->at(i)->vertex->position;
        }
        F /= degree;
        new_vertex_point[index] = (1.0 - an) * F + an * it->second->position;
    }
    Mesh subdivision_mesh;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        subdivision_mesh.addVertex(index, new_vertex_point[index]);
    }
    int face_idx = 0;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        // int index = it->first;
        HalfEdgeEdge *edge = it->second->edge;
        HalfEdgeEdge *tmp = edge;
        vector<int> original_vertex_index;
        vector<int> edge_vertex_index;
        do {
            pair<int, int> endpoint(tmp->vertex->vertex_id,
                                    tmp->pair->vertex->vertex_id);
            subdivision_mesh.addVertex(edge_point_index[endpoint],
                                       edge_point[endpoint]);
            edge_vertex_index.emplace_back(edge_point_index[endpoint]);
            original_vertex_index.emplace_back(tmp->vertex->vertex_id);
            tmp = tmp->next;
        } while (tmp != edge);
        vector<int> final_vert_index(3, 0);
        final_vert_index[0] = edge_vertex_index[0];
        final_vert_index[1] = original_vertex_index[0];
        final_vert_index[2] = edge_vertex_index[1];
        subdivision_mesh.addFace(face_idx++, final_vert_index);
        final_vert_index[0] = edge_vertex_index[1];
        final_vert_index[1] = original_vertex_index[1];
        final_vert_index[2] = edge_vertex_index[2];
        subdivision_mesh.addFace(face_idx++, final_vert_index);
        final_vert_index[0] = edge_vertex_index[2];
        final_vert_index[1] = original_vertex_index[2];
        final_vert_index[2] = edge_vertex_index[0];
        subdivision_mesh.addFace(face_idx++, final_vert_index);
        final_vert_index[0] = edge_vertex_index[0];
        final_vert_index[1] = edge_vertex_index[1];
        final_vert_index[2] = edge_vertex_index[2];
        subdivision_mesh.addFace(face_idx++, final_vert_index);
    }
    // cout<<"finalize"<<endl;
    subdivision_mesh.meshFinalized();
    deepCopyWithMesh(subdivision_mesh);
}

void Mesh::Subdivision(SubdivisionType type, int level) {
    for (int i = 0; i < level; ++i) {
        switch (type) {
        case LOOP_SUBDIVISION:
            LoopSubdivision();
            break;
        case CATNULLCLARK_SUBDIVISION:
            CatmullClarkSubdivision();
            break;
        }
    }
}

void Mesh::geodesicDistanceWithHeatFlow(int vertex_id) {
    float m = 1.0f;
    float h = 0.1f;
    float t = m * h * h;
    vector<Triplet<float>> A_coefficients;
    vector<Triplet<float>> Lc_coefficients;

    SparseMatrix<float> A(max_vert_idx, max_vert_idx);
    SparseMatrix<float> Lc(max_vert_idx, max_vert_idx);
    // SparseMatrix<float> K = A - Lc;
    VectorXf delta = VectorXf::Zero(max_vert_idx);
    delta(vertex_id) = 1.0;
    // step I compute per vertex miu
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        HeatFlowBasedMethod hfbm;
        unique_ptr<vector<HalfEdgeEdge *>> edge_set = getAdjacentEdge(i);
        float Ai = 0;
        // float h = 0;
        int degree = edge_set->size();
        for (int k = 0; k < degree; ++k) {
            if (edge_set->at(k)->face) {
                Vector3f e0 =
                    edge_set->at(k)->vertex->position - it->second->position;
                Vector3f e1 = edge_set->at(k)->next->vertex->position -
                              it->second->position;
                float area = e0.cross(e1).norm() / 2.0;
                Ai += area;
            }
        }
        // h /= degree;
        hfbm.time_step = m * h * h;
        Ai /= 3;
        A_coefficients.emplace_back(i, i, Ai);
        float sum = 0.0;
        for (int k = 0; k < degree; ++k) {
            float cot_alpha = 0.0;
            float cot_beta = 0.0;
            HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
            if (edge_set->at(k)->face) {
                Vector3f left_vec = (vertex_map[i]->position -
                                     edge_set->at(k)->next->vertex->position)
                                        .normalized();
                Vector3f left_pair_vec =
                    (edge_set->at(k)->vertex->position -
                     edge_set->at(k)->next->vertex->position)
                        .normalized();
                float cos_alpha = left_vec.dot(left_pair_vec);
                float sin_alpha = left_vec.cross(left_pair_vec).norm();
                // cout<<"cos_alpha="<<cos_alpha<<",sin_alpha="<<sin_alpha<<endl;
                cot_alpha = cos_alpha / sin_alpha;
            }
            if (edge_set->at(k)->pair->face) {
                Vector3f right_vec =
                    (vertex_map[i]->position - neighbor->vertex->position)
                        .normalized();
                Vector3f right_vec_pair = (edge_set->at(k)->vertex->position -
                                           neighbor->vertex->position)
                                              .normalized();
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                // cout<<"cos_beta="<<cos_beta<<",sin_beta="<<sin_beta<<endl;
                cot_beta = cos_beta / sin_beta;
            }
            int j = edge_set->at(k)->vertex->vertex_id;
            float cot_val = (cot_alpha + cot_beta) / 2.0;
            if (isnan(cot_val)) {
                // cout<<"nan value"<<endl;
                cot_val = 0.0;
            }
            const float eps = 1e-6f;
            const float cotan_max = cos(eps) / sin(eps);
            cot_val = std::clamp(cot_val, -cotan_max, cotan_max);

            sum += cot_val;
            Lc_coefficients.emplace_back(i, j, cot_val);
        }
        Lc_coefficients.emplace_back(i, i, -sum);
        heat[i] = hfbm;
        //        if(it->second->isBoundary)
        //            delta(i) = 1.0;
    }
    A.setFromTriplets(A_coefficients.begin(), A_coefficients.end());
    Lc.setFromTriplets(Lc_coefficients.begin(), Lc_coefficients.end());
    // delta = A * delta;
    // cout<<Lc<<endl;
    SparseMatrix<float> L = A - t * Lc;
    // cout<<L<<endl;
    SparseLU<SparseMatrix<float>> LinearSolver;
    // ConjugateGradient<SparseMatrix<float>> LinearSolver;
    LinearSolver.compute(L);
    VectorXf miu = LinearSolver.solve(delta);
    // cout<<"miu="<<miu<<endl;
    // step II, compute per face X and per vertex divergence of X
    unordered_map<int, Vector3f> X;
    for (auto it = face_map.begin(); it != face_map.end(); ++it) {
        int index = it->first;
        Vector3f gradient(0.0, 0.0, 0.0);
        HalfEdgeEdge *edge = it->second->edge;
        int v0 = edge->vertex->vertex_id;
        int v1 = edge->next->vertex->vertex_id;
        int v2 = edge->pair->vertex->vertex_id;
        Vector3f e0 = vertex_map[v2]->position - vertex_map[v1]->position;
        Vector3f e1 = vertex_map[v0]->position - vertex_map[v2]->position;
        Vector3f e2 = vertex_map[v1]->position - vertex_map[v0]->position;
        float Af = e2.cross(-e1).norm() / 2.0;

        gradient += miu(v0) * it->second->normal.cross(e0);
        gradient += miu(v1) * it->second->normal.cross(e1);
        gradient += miu(v2) * it->second->normal.cross(e2);
        gradient /= (2.0 * Af);
        X[index] = -gradient.normalized();
        //        cout<<miu(v0)<<" "<<miu(v1)<<" "<<miu(v2)<<endl;
        //        cout<<"normal="<<it->second->normal<<endl;
    }
    VectorXf divergence_X = VectorXf::Zero(max_vert_idx);
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        unique_ptr<vector<HalfEdgeEdge *>> edge_set = getAdjacentEdge(index);
        int size = edge_set->size();
        for (int i = 0; i < size; ++i) {
            if (edge_set->at(i)->pair->face) {
                int v0 = edge_set->at(i)->pair->vertex->vertex_id;
                int v1 = edge_set->at(i)->vertex->vertex_id;
                int v2 = edge_set->at(i)->pair->next->vertex->vertex_id;
                Vector3f e0 =
                    vertex_map[v2]->position - vertex_map[v1]->position;
                Vector3f e1 =
                    vertex_map[v2]->position - vertex_map[v0]->position;
                Vector3f e2 =
                    vertex_map[v1]->position - vertex_map[v0]->position;
                float cos_theta1 = e0.normalized().dot(-e2.normalized());
                float sin_theta1 =
                    e0.normalized().cross(-e2.normalized()).norm();
                float cot_theta1 = cos_theta1 / sin_theta1;
                float cos_theta2 = e0.normalized().dot(e1.normalized());
                float sin_theta2 =
                    e0.normalized().cross(e1.normalized()).norm();
                float cot_theta2 = cos_theta2 / sin_theta2;
                if (isnan(cot_theta1))
                    cot_theta1 = 0.0;
                if (isnan(cot_theta2))
                    cot_theta2 = 0.0;
                const float eps = 1e-6f;
                const float cotan_max = cos(eps) / sin(eps);
                // cout<<"e0="<<e0<<",e1="<<e1<<",e2="<<e2<<endl;
                cot_theta1 = std::clamp(cot_theta1, -cotan_max, cotan_max);
                cot_theta2 = std::clamp(cot_theta2, -cotan_max, cotan_max);
                int face_id = edge_set->at(i)->pair->face->face_id;
                // cout<<"X="<<X[face_id]<<endl;
                divergence_X(index) += cot_theta1 * e1.dot(X[face_id]) +
                                       cot_theta2 * e2.dot(X[face_id]);
            }
        }
        divergence_X(index) /= 2.0;
    }
    // step III, compute per vertex geodesic distance
    // ConjugateGradient<SparseMatrix<float>> LinearSolverIII;
    SparseLU<SparseMatrix<float>> LinearSolverIII;
    // cout<<"Lc="<<Lc<<endl;
    LinearSolverIII.compute(Lc);
    // cout<<"divergence_X="<<divergence_X<<endl;
    VectorXf phi = LinearSolverIII.solve(divergence_X);
    float min_coff = phi.minCoeff();
    // cout<<"phi="<<phi<<endl;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int index = it->first;
        heat[index].distance = phi(index) - min_coff;
        heat[index].heat_miu = miu(index);
        // cout<<"index="<<index<<", heat="<<miu(index)<<",
        // dist="<<heat[index].distance<<endl;
    }
}

void Mesh::ComputeVertexNormal() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        Vector3f normal =
            ComputeNormal(it->second->position, getAllAdjacentEdge(i));
        if (it->second->normal == Vector3f::Zero()) {
            vertex_map[i]->normal = normal;
        }
    }
}

void Mesh::meshFinalized() {
    // use for mesh simplify (qudric error algorithm)
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        updateErrorMap(i, getAllAdjacentEdge(i));
    }
    for (auto it = edge_map.begin(); it != edge_map.end(); ++it) {
        int u = it->first.first;
        int v = it->first.second;
        EdgePair edgePair(u, v);
        if (edge_pair.find(edgePair) == edge_pair.end()) {
            updateEdgePair(edgePair);
            edge_pair.insert(edgePair);
            vector<int> adjacent_vert = getAdjacentVertex(u, v);
            quadric_error.insert({edgePair, adjacent_vert});
            // cout<<"u="<<edgePair.u<<",v="<<edgePair.v<<",error="<<edgePair.error<<endl;
        }
    }
    if (!component_map.size()) {
        if (max_face_idx) {
            SmoothDescriptor sd;
            sd.face_range = {0, max_face_idx};
            sd.smooth = 0;
            component_map["MetaDefaultComponent"].smooth_desc.emplace_back(sd);
            MaterialDescriptor md;
            md.face_range = {0, max_face_idx};
            md.material_name = "MetaDefaultMaterial";
            component_map["MetaDefaultComponent"].material_desc.emplace_back(
                md);
        }
        if (max_vert_idx) {
            component_map["MetaDefaultComponent"].vertex_range =
                pair<int, int>(0, max_vert_idx);
        }
        materials["MetaDefaultMaterial"] = material;
    }
    ComputeVertexNormal();
    // model = translation * rotation * scale;
    render_buffer.resize(max_vert_idx * 16, 0.0f);
    uniform_buffer.resize(max_vert_idx * 64, 0.0f);
    centriod.setZero();
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        centriod += it->second->position;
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
        render_buffer[i * 16 + 11] =
            joint_size ? it->second->skin.weights[0] : 0.25;
        render_buffer[i * 16 + 12] =
            joint_size ? it->second->skin.weights[1] : 0.25;
        render_buffer[i * 16 + 13] =
            joint_size ? it->second->skin.weights[2] : 0.25;
        render_buffer[i * 16 + 14] =
            joint_size ? it->second->skin.weights[3] : 0.25;
        // joint size
        render_buffer[i * 16 + 15] = (float)joint_size;
        glm::mat4 identity_mat(1.0);
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k < 16; ++k) {
                uniform_buffer[i * 64 + j * 16 + k] =
                    *(glm::value_ptr(identity_mat) + k);
            }
        }
        for (int j = 0; j < joint_size; ++j) {
            for (int k = 0; k < 16; ++k) {
                uniform_buffer[i * 64 + j * 16 + k] =
                    *(glm::value_ptr(it->second->skin.joints[j]->jointMatrix) +
                      k);
            }
        }
    }
    centriod /= vertex_map.size();
    Texture tex;
    for (auto comp = component_map.begin(); comp != component_map.end();
         ++comp) {
        for (size_t i = 0; i < comp->second.material_desc.size(); ++i) {
            int start = comp->second.material_desc[i].face_range.first;
            int end = comp->second.material_desc[i].face_range.second;
            string mtl_name = comp->second.material_desc[i].material_name;
            if (materials[mtl_name]->diffuseTextureId == 0) {
                // cout << "no diff" << endl;
                materials[mtl_name]->diffuseTextureId =
                    tex.createTexture(materials[mtl_name]->kd);
            }
            if (materials[mtl_name]->normTextureId == 0) {
                // cout << "no normal" << endl;
                Vector3f default_normal(0.5, 0.5, 1.0);
                materials[mtl_name]->normTextureId =
                    tex.createTexture(default_normal);
            }
            for (int j = start; j < end; ++j) {
                if (face_map.find(j) != face_map.end()) {
                    if (faces_index[j].size() == 3) {
                        triangle_index_buffer[comp->first][mtl_name]
                            .emplace_back(faces_index[j][0]);
                        triangle_index_buffer[comp->first][mtl_name]
                            .emplace_back(faces_index[j][1]);
                        triangle_index_buffer[comp->first][mtl_name]
                            .emplace_back(faces_index[j][2]);
                    } else {
                        non_triangle_face_index[comp->first][mtl_name]
                            .emplace_back(j);
                    }
                }
            }
        }
    }
    buildHierachyBoundBox();
}

void Mesh::updateRenderBuffer(int update_mode) {
    vector<vector<float>> &light_transport_coeff =
        viewers->getLightTransportCoeff(this);
    vector<float> &light_coeff = viewers->getLightCoeff();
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
        if (update_mode & 0x8) {
            Vector3f La(0.0f, 0.0f, 0.0f);
            for (int order = 0; order < light_coeff.size() / 3; ++order) {
                Vector3f tmp(light_coeff[3 * order], light_coeff[3 * order + 1],
                             light_coeff[3 * order + 2]);
                La += tmp * light_transport_coeff[i][order];
            }
            render_buffer[16 * i + 8] = La.x();
            render_buffer[16 * i + 9] = La.y();
            render_buffer[16 * i + 10] = La.z();
        }
    }
}

void Mesh::addVertex(int idx, Eigen::Vector3f &vert) {
    HalfEdgeVertex *vertex = new HalfEdgeVertex(idx, vert);
    vertex_map[idx] = vertex;
    if (idx > max_vert_idx - 1)
        max_vert_idx = idx + 1;
}

void Mesh::boundryEdgeRepair(HalfEdgeEdge *edge, int index) {
    HalfEdgeVertex *vert0 = vertex_map[index];
    HalfEdgeVertex *vert1 = edge->vertex;
    vert0->isBoundary = true;
    int u = vert0->vertex_id;
    int v = vert1->vertex_id;
    HalfEdgeEdge *new_edge = nullptr;
    if (edge_map.find(pair<int, int>(v, u)) != edge_map.end()) {
        new_edge = edge_map[pair<int, int>(v, u)];
    } else {
        new_edge = new HalfEdgeEdge(vert0);
        new_edge->isBoundary = true;
        edge_map[pair<int, int>(v, u)] = new_edge;
        edge_map[pair<int, int>(v, u)]->pair = edge_map[pair<int, int>(u, v)];
        edge_map[pair<int, int>(u, v)]->pair = edge_map[pair<int, int>(v, u)];
    }
    HalfEdgeEdge *tmp_edge = new_edge;
    while (tmp_edge->pair) {
        HalfEdgeEdge *tmp = tmp_edge->pair->next;
        if (tmp == NULL) {
            tmp_edge->pair->next = new_edge;
            new_edge->prev = tmp_edge->pair;
            return;
        }
        if (tmp->isBoundary == true)
            break;
        tmp_edge = tmp;
    }
    boundryEdgeRepair(tmp_edge, v);
    tmp_edge->pair->next = new_edge;
    new_edge->prev = tmp_edge->pair;
}

HalfEdgeEdge *getEndEdge(HalfEdgeEdge *edge) {
    HalfEdgeEdge *tmp = edge;
    HalfEdgeEdge *prev_edge = edge;
    do {
        prev_edge = tmp;
        tmp = tmp->next;
    } while (tmp != NULL && tmp != edge);
    return prev_edge;
}

#define NO_EDGE 0
#define HAVE_EDGE 1

MeshResult Mesh::addFace(int idx, vector<int> &vert_idx) {
    // cout<<idx<<endl;
    unordered_map<int, HalfEdgeEdge *> vert_to_neg_edge;
    unordered_map<int, HalfEdgeEdge *> vert_to_pos_edge;
    unordered_map<int, int> vert_to_trait;
    int size = vert_idx.size();
    for (int i = size - 1; i >= 0; --i) {
        int j = (i - 1 < 0) ? (size - 1) : (i - 1);
        int u = vert_idx[i];
        int v = vert_idx[j];
        auto edge_it = edge_map.find(pair<int, int>(v, u));
        if (edge_it != edge_map.end() && edge_it->second->face != NULL) {
            cout << "edge dup, could lead to unmanifold" << endl;
            return MeshFail;
        }
    }
    for (int i = size - 1; i >= 0; --i) {
        int j = (i - 1 < 0) ? (size - 1) : (i - 1);
        int u = vert_idx[i];
        int v = vert_idx[j];
        auto edge_it = edge_map.find(pair<int, int>(v, u));
        auto vert_it = vertex_map.find(u);
        if (edge_it != edge_map.end()) {
            if (edge_it->second->face != NULL) {
                cout << "dup edge" << endl;
                return MeshFail;
            }
            edge_it->second->isBoundary = false;
            vert_to_neg_edge[u] = edge_map[pair<int, int>(u, v)];
            vert_to_pos_edge[v] = edge_map[pair<int, int>(v, u)];
            vert_to_trait[u] = HAVE_EDGE;
            // cout << "trait have edge" << endl;
        } else {
            if (vert_it == vertex_map.end()) {
                cout << "vertex " << u << " is not added" << endl;
                return MeshFail;
            }
            HalfEdgeEdge *pos_edge = new HalfEdgeEdge(vertex_map[u]);
            HalfEdgeEdge *neg_edge = new HalfEdgeEdge(vertex_map[v]);
            neg_edge->isBoundary = true;

            vertex_map[u]->isBoundary = true;
            vertex_map[v]->isBoundary = true;
            pos_edge->pair = neg_edge;
            neg_edge->pair = pos_edge;
            edge_map[pair<int, int>(u, v)] = neg_edge;
            edge_map[pair<int, int>(v, u)] = pos_edge;
            vert_to_neg_edge[u] = neg_edge;
            vert_to_pos_edge[v] = pos_edge;
            vert_to_trait[u] = NO_EDGE;
            // cout << "trait no edge" << endl;
        }
    }
    HalfEdgeFace *face = NULL;
    for (int i = size - 1; i >= 0; --i) {
        int j = (i - 1 < 0) ? (size - 1) : (i - 1);
        int k = (i + 1) % size;
        int u = vert_idx[i];
        int v = vert_idx[j];
        int w = vert_idx[k];
        if (i == size - 1) {
            face = new HalfEdgeFace(idx, vert_to_pos_edge[v]);
            face_map[idx] = face;
        }
        if (vert_to_trait[u] == NO_EDGE) {
            if (vert_to_trait[w] != HAVE_EDGE) {
                vert_to_neg_edge[u]->prev = vert_to_neg_edge[w];
                vert_to_neg_edge[w]->next = vert_to_neg_edge[u];
                // cout<<"no edge"<<endl;
            } else {
                edge_map[pair<int, int>(u, w)]->prev->next =
                    vert_to_neg_edge[u];
                vert_to_neg_edge[u]->prev =
                    edge_map[pair<int, int>(u, w)]->prev;
            }
        } else {
            // cout<<"have edge"<<endl;
            if (vert_to_trait[w] != HAVE_EDGE) {
                // cout<<"sub not have edge"<<endl;
                // getPrevAndNextEdge(u, prev_and_next);
                edge_map[pair<int, int>(v, u)]->next->prev =
                    vert_to_neg_edge[w];
                vert_to_neg_edge[w]->next =
                    edge_map[pair<int, int>(v, u)]->next;
            } else {
                // cout<<"sub have edge"<<endl;
                HalfEdgeEdge *next_edge = edge_map[pair<int, int>(v, u)]->next;
                HalfEdgeEdge *prev_edge = edge_map[pair<int, int>(u, w)]->prev;
                prev_edge->next = next_edge;
                next_edge->prev = prev_edge;
                vertex_map[u]->isBoundary = false;
            }
        }
        vert_to_pos_edge[v]->face = face;
        vertex_map[v]->edge = vert_to_pos_edge[v];
        vert_to_pos_edge[v]->next = vert_to_pos_edge[u];
        vert_to_pos_edge[u]->prev = vert_to_pos_edge[v];
    }
    //    cout<<"pre end"<<endl;
    //    ComputeVertexNormal();
    //    cout<<"end"<<endl;
    if (idx >= faces_index.size())
        faces_index.resize(idx + 1);
    faces_index[idx] = vert_idx;
    max_face_idx = faces_index.size();
    return MeshSuccess;
}

void Mesh::updateErrorMap(int idx, vector<HalfEdgeEdge *> *edge_set) {
    Matrix4f Q = Matrix4f::Zero();
    Vector3f pos = vertex_map[idx]->position;
    int m = edge_set->size();
    for (int j = m - 1; j >= 0; --j) {
        if (edge_set->at(j)->face != NULL) {
            Vector3f normal = edge_set->at(j)->face->normal;
            float d = -(normal.x() * pos.x() + normal.y() * pos.y() +
                        normal.z() * pos.z());
            Vector4f p(normal.x(), normal.y(), normal.z(), d);
            // cout << "a, b, c, d = " << normal.x() <<", "<< normal.y() << ", "
            // << normal.z() << "," << d << endl;
            Q += p * p.transpose();
        }
    }
    error_map[idx] = Q;
}

void Mesh::updateEdgePair(EdgePair &ep) {
    Matrix4f Q = error_map[ep.u] + error_map[ep.v];
    Vector4f b(0.0f, 0.0f, 0.0f, 1.0f);
    Matrix4f Q_differential = Q;
    Q_differential(3, 0) = 0.0f;
    Q_differential(3, 1) = 0.0f;
    Q_differential(3, 2) = 0.0f;
    Q_differential(3, 3) = 1.0f;
    Vector4f v_bar = Q_differential.householderQr().solve(b);
    float error = v_bar.transpose() * Q * v_bar;
    ep.error = error;
    ep.newPos = Vector3f(v_bar.x(), v_bar.y(), v_bar.z());
}

void Mesh::updateQuadricError(int idx) {
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(idx);
    for (size_t i = 0; i < edge_set->size(); ++i) {
        auto it =
            edge_pair.find(EdgePair(idx, edge_set->at(i)->vertex->vertex_id));
        vector<int> adjacent_vert =
            getAdjacentVertex(idx, edge_set->at(i)->vertex->vertex_id);
        if (it == edge_pair.end()) {
            EdgePair ep(idx, edge_set->at(i)->vertex->vertex_id);
            updateErrorMap(idx, edge_set);
            updateEdgePair(ep);
            // cout<<"new ep, u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            quadric_error.insert({ep, adjacent_vert});
            edge_pair.insert(ep);
        } else {
            EdgePair ep = *it;
            // cout<<"ep, u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            auto quadric_it = quadric_error.find(ep);
            updateErrorMap(idx, edge_set);
            updateEdgePair(ep);
            // cout<<"after ep,
            // u="<<ep.u<<",v="<<ep.v<<",error="<<ep.error<<endl;
            if (quadric_it != quadric_error.end()) {
                quadric_error.erase(quadric_it);
            }
            quadric_error.insert({ep, adjacent_vert});
            edge_pair.erase(it);
            edge_pair.insert(ep);
        }
    }
    delete edge_set;
}

void Mesh::deleteQuadricError(int idx, vector<HalfEdgeEdge *> *edge_set) {
    for (size_t i = 0; i < edge_set->size(); ++i) {
        auto it =
            edge_pair.find(EdgePair(idx, edge_set->at(i)->vertex->vertex_id));
        EdgePair ep = *it;
        quadric_error.erase(ep);
        edge_pair.erase(it);
    }
}

void Mesh::edgeContraction(int u, int v, Vector3f &newPos,
                           vector<int> &adjacent_vert) {
    if (vertex_map[v]->isBoundary) {
        cout << "boundry" << endl;
        vertex_map[u]->isBoundary = true;
    }
    vertex_map[u]->position = newPos;
    HalfEdgeEdge *prev_edge = nullptr;
    HalfEdgeEdge *record_edge = nullptr;
    HalfEdgeEdge *prev_boundry = nullptr;
    HalfEdgeEdge *succ_boundry = nullptr;
    bool face2_exist = false;
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(v);
    cout << "size=" << edge_set->size() << endl;
    int index = 0;
    for (size_t i = 0; i < edge_set->size(); ++i) {
        if (edge_set->at(i)->vertex->vertex_id == u) {
            index = i;
            break;
        }
    }
    for (size_t i = 0; i < edge_set->size(); ++i) {
        HalfEdgeEdge *edge = edge_set->at((i + index) % edge_set->size());
        int vert_id = edge->vertex->vertex_id;
        if (edge_set->at(index % edge_set->size())->vertex->vertex_id != u) {
            cout << "no edge" << endl;
            break;
        }
        if (vert_id == u) {
            cout << "uv edge" << endl;
            edge_map.erase(pair<int, int>(u, v));
            edge_map.erase(pair<int, int>(v, u));
            if (edge->face) {
                face_map.erase(edge->face->face_id);
            }
            if (edge->pair->face) {
                face_map.erase(edge->pair->face->face_id);
            }
            if (!edge->face && edge->pair->face) {
                cout << "1" << endl;
                prev_boundry = getEndEdge(edge);
                // prev_boundry = edge->prev;
                succ_boundry = edge->next;
                // cout<<"p="<<prev_boundry<<",s="<<succ_boundry<<endl;
            } else if (edge->face && !edge->pair->face) {
                cout << "2" << endl;
                prev_boundry = getEndEdge(edge->pair);
                // prev_boundry = edge->pair->prev;
                succ_boundry = edge->pair->next;
                // cout<<"p="<<prev_boundry<<",s="<<succ_boundry<<endl;
            } else if (!edge->face && !edge->pair->face) {
                cout << "3" << endl;
                prev_boundry = getEndEdge(edge->pair);
                // prev_boundry = edge->pair->prev;
                succ_boundry = edge->next;
                cout << "p=" << prev_boundry << ",s=" << succ_boundry << endl;
                if (edge_set->size() == 1) {
                    prev_boundry->next = succ_boundry;
                    record_edge = succ_boundry;
                    cout << "p=" << prev_boundry << ",s=" << succ_boundry
                         << endl;
                }
            }
        } else {
            edge->pair->vertex = vertex_map[u];
            if (edge_map.find(pair<int, int>(u, vert_id)) != edge_map.end()) {
                if (edge_map[pair<int, int>(v, vert_id)]->next ==
                    edge_map[pair<int, int>(vert_id, u)]) {
                    cout << "shared face1" << endl;
                    record_edge = edge_map[pair<int, int>(u, vert_id)];
                    edge_map.erase(pair<int, int>(vert_id, u));
                    edge_map.erase(pair<int, int>(v, vert_id));
                    edge_map[pair<int, int>(vert_id, u)] = edge->pair;
                    edge_map[pair<int, int>(vert_id, u)]->pair =
                        edge_map[pair<int, int>(u, vert_id)];
                    edge_map[pair<int, int>(u, vert_id)]->pair =
                        edge_map[pair<int, int>(vert_id, u)];
                    prev_edge = edge_map[pair<int, int>(vert_id, u)];
                    vertex_map[vert_id]->edge = prev_edge;
                } else {
                    cout << "shared face2" << endl;
                    face2_exist = true;
                    HalfEdgeEdge *next_edge =
                        edge_map[pair<int, int>(v, vert_id)]->next;
                    record_edge = edge_map[pair<int, int>(u, vert_id)];
                    edge_map[pair<int, int>(u, vert_id)]->next = next_edge;
                    if (prev_edge) {
                        prev_edge->next = edge_map[pair<int, int>(u, vert_id)];
                        if (prev_edge->face) {
                            edge_map[pair<int, int>(u, vert_id)]->face =
                                prev_edge->face;
                            prev_edge->face->edge =
                                edge_map[pair<int, int>(u, vert_id)];
                            //                            HalfEdgeEdge *tmp =
                            //                            prev_edge;
                            //                            if(prev_edge->face){
                            //                                do{
                            //                                    cout<<"face
                            //                                    id="<<tmp->face->face_id<<",vert="<<tmp->vertex->vertex_id<<endl;
                            //                                    tmp =
                            //                                    tmp->next;
                            //                                }while(tmp!=prev_edge);
                            //                            }
                        } else {
                            edge_map[pair<int, int>(u, vert_id)]->face =
                                nullptr;
                            edge_map[pair<int, int>(u, vert_id)]->isBoundary =
                                true;
                        }
                    } else {
                        edge_map[pair<int, int>(u, vert_id)]->face = nullptr;
                        edge_map[pair<int, int>(u, vert_id)]->isBoundary = true;
                        prev_boundry->next =
                            edge_map[pair<int, int>(u, vert_id)];
                    }
                    edge_map.erase(pair<int, int>(v, vert_id));
                    edge_map.erase(pair<int, int>(vert_id, v));
                    vertex_map[vert_id]->edge =
                        edge_map[pair<int, int>(vert_id, u)];
                }
            } else {
                cout << "new face3" << endl;
                HalfEdgeEdge *next_edge =
                    edge_map[pair<int, int>(v, vert_id)]->next;
                //                if(prev_edge)
                //                    next_edge->next = prev_edge;
                edge_map.erase(pair<int, int>(v, vert_id));
                edge_map.erase(pair<int, int>(vert_id, v));
                edge_map[pair<int, int>(vert_id, u)] = edge->pair;
                edge_map[pair<int, int>(u, vert_id)] =
                    new HalfEdgeEdge(edge->vertex);
                record_edge = edge_map[pair<int, int>(u, vert_id)];
                edge_map[pair<int, int>(u, vert_id)]->pair = edge->pair;
                edge->pair->pair = edge_map[pair<int, int>(u, vert_id)];
                edge_map[pair<int, int>(u, vert_id)]->next = next_edge;
                if (prev_edge) {
                    prev_edge->next = edge_map[pair<int, int>(u, vert_id)];
                    if (prev_edge->face) {
                        edge_map[pair<int, int>(u, vert_id)]->face =
                            prev_edge->face;
                        prev_edge->face->edge = prev_edge;
                        //                        HalfEdgeEdge *tmp = prev_edge;
                        //                        do{
                        //                            cout<<"face
                        //                            id="<<tmp->face->face_id<<",vert="<<tmp->vertex->vertex_id<<endl;
                        //                            tmp = tmp->next;
                        //                        }while(tmp!=prev_edge);
                    } else {
                        edge_map[pair<int, int>(u, vert_id)]->face = nullptr;
                        edge_map[pair<int, int>(u, vert_id)]->isBoundary = true;
                    }
                } else {
                    edge_map[pair<int, int>(u, vert_id)]->isBoundary = true;
                    edge_map[pair<int, int>(u, vert_id)]->face = nullptr;
                    prev_boundry->next = edge_map[pair<int, int>(u, vert_id)];
                }
                prev_edge = edge_map[pair<int, int>(vert_id, u)];
                vertex_map[vert_id]->edge = prev_edge;
            }
        }
    }
    if (prev_edge && !face2_exist) {
        prev_edge->isBoundary = true;
        prev_edge->next = succ_boundry;
    }
    vertex_map[u]->edge = record_edge;
    // cout<<"isboundry="<<vertex_map[u]->isBoundary<<endl;
    vector<HalfEdgeEdge *> *edge_set1 = getAllAdjacentEdge(u);
    for (size_t i = 0; i < edge_set1->size(); ++i) {
        cout << "adjcent=" << edge_set1->at(i)->vertex->vertex_id << endl;
    }
    for (size_t i = 0; i < adjacent_vert.size(); ++i) {
        int tmp_u = adjacent_vert[i];
        cout << "tmp_u=" << tmp_u << endl;
    }
    vertex_map.erase(v);
    cout << "before" << endl;
    ComputeVertexNormal();
    cout << "end" << endl;
    //    edge_set = getAllAdjacentEdge(u);
    //    for(size_t i = 0; i < edge_set->size(); ++i){
    //        cout<<"adjcent="<<edge_set->at(i)->vertex->vertex_id<<endl;
    //    }
    for (size_t i = 0; i < adjacent_vert.size(); ++i) {
        int tmp_u = adjacent_vert[i];
        // cout<<"tmp_u="<<tmp_u<<endl;
        //        edge_set = getAllAdjacentEdge(tmp_u);
        //        for(size_t j = 0; j < edge_set->size(); ++j){
        //            cout<<"adjcent="<<edge_set->at(j)->vertex->vertex_id<<endl;
        //        }
        updateQuadricError(tmp_u);
    }
    updateQuadricError(u);
    deleteQuadricError(v, edge_set);
    delete edge_set;
}

void Mesh::deleteFace(int idx) {
    HalfEdgeEdge *edge = face_map[idx]->edge;
    HalfEdgeEdge *tmp = edge;
    vector<HalfEdgeEdge *> edge_set;
    do {
        edge_set.emplace_back(tmp);
        tmp = tmp->next;
    } while (tmp != edge);
    for (int i = 0; i < edge_set.size(); ++i) {
        if (edge_set[i]->pair->isBoundary) {
            int v = edge_set[i]->vertex->vertex_id;
            int u = edge_set[i]->pair->vertex->vertex_id;
            cout << "boundry" << endl;
        } else {
            edge_set[i]->isBoundary = true;
            edge_set[i]->vertex->isBoundary = true;
        }
    }
    face_map.erase(idx);
    cout << "before" << endl;
    ComputeVertexNormal();
    cout << "end" << endl;
}

void Mesh::genLOD(int level) {
    int n = vertex_map.size();
    if (level >= n)
        return;
    for (int k = 0; k < level; ++k) {
        auto it = quadric_error.begin();
        if (it == quadric_error.end())
            break;
        Vector3f newPos = it->first.newPos;
        cout << "u=" << it->first.u << ",v=" << it->first.v << endl;
        edgeContraction(it->first.u, it->first.v, newPos, it->second);
    }
    //    for(int k = 0; k < level; ++k){
    //        auto it = vertex_map.begin();
    //        int i = it->first;
    //        cout<<"i="<<i<<endl;
    //        deleteVertex(i);
    //    }
    //    for(int k = 0; k < level; ++k){
    //        auto it = face_map.begin();
    //        if(it == face_map.end())
    //            break;
    //        int i = it->first;
    //        cout<<"i="<<i<<endl;
    //        deleteFace(i);
    //    }
}

vector<HalfEdgeFace *> *Mesh::getAllAdjacentFace(int index) {
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(index);
    int n = edge_set->size();
    vector<HalfEdgeFace *> *face_set = new vector<HalfEdgeFace *>();
    for (int i = 0; i < n; ++i) {
        if (edge_set->at(i)->face) {
            int face_idx = edge_set->at(i)->face->face_id;
            face_set->emplace_back(face_map[face_idx]);
        }
    }
    return face_set;
}

void Mesh::deleteVertex(int idx) {
    HalfEdgeVertex *vert = vertex_map[idx];
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(idx);
    int n = edge_set->size();
    vector<int> vert_idx;
    int face_idx = 0;
    vector<HalfEdgeEdge *> prev_edge;
    vector<HalfEdgeEdge *> succ_edge;
    vector<int> boundry_index;
    HalfEdgeFace *newFace = nullptr;
    cout << "edge size: " << n << endl;
    for (int i = n - 1; i >= 0; --i) {
        HalfEdgeEdge *edge = edge_set->at(i);
        HalfEdgeFace *face = edge->face;
        vector<int> face_vert;
        int face_vert_index = 0;
        if (face) {
            HalfEdgeEdge *tmp_edge = face->edge;
            do {
                if (tmp_edge->vertex->vertex_id == idx) {
                    face_vert_index = face_vert.size();
                } else
                    face_vert.emplace_back(tmp_edge->vertex->vertex_id);
                cout << "u=" << tmp_edge->vertex->vertex_id << endl;
                tmp_edge = tmp_edge->next;
            } while (tmp_edge != face->edge);
            for (int j = 0; j < face_vert.size(); ++j) {
                int v_id = face_vert[(j + face_vert_index) % face_vert.size()];
                int sz = vert_idx.size();
                if (!sz || v_id != vert_idx[sz - 1]) {
                    vert_idx.emplace_back(v_id);
                }
            }
            face_idx = face->face_id;
            cout << "face idx = " << face_idx << endl;
            face_map.erase(face->face_id);
        } else {
            boundry_index.emplace_back(vert_idx.size());
            cout << "boundry=" << vert_idx.size() << endl;
            succ_edge.emplace_back(edge->next);
            HalfEdgeEdge *tmp = edge;
            HalfEdgeEdge *prev_tmp_edge = nullptr;
            while (tmp->vertex->vertex_id != idx) {
                cout << "loop=" << tmp->vertex->vertex_id << endl;
                prev_tmp_edge = tmp;
                tmp = tmp->next;
            }
            prev_edge.emplace_back(prev_tmp_edge);
        }
        edge_map.erase(pair<int, int>(idx, edge->vertex->vertex_id));
        edge_map.erase(pair<int, int>(edge->vertex->vertex_id, idx));
    }
    if (!vert->isBoundary && vert_idx.size() > 1)
        vert_idx.pop_back();
    int m = vert_idx.size();
    for (int i = 0; i < m; ++i)
        cout << "after u=" << vert_idx[i] << endl;
    if (vert->isBoundary) {
        int k = boundry_index.size();
        cout << "m=" << m << ",k=" << k << endl;
        for (int i = 0; i < k; ++i) {
            int left = boundry_index[i];
            int right = boundry_index[(i + 1) % k];
            HalfEdgeEdge *p_edge = prev_edge[(i + 1) % k];
            HalfEdgeEdge *s_edge = succ_edge[(i + 1) % k];
            int l = left;
            int r = right;
            if (i == k - 1)
                r = right + m;
            for (int j = l; j < r; ++j) {
                if (m == 0)
                    break;
                int u = vert_idx[j % m];
                int v = vert_idx[(j + 1) % m];
                int w = vert_idx[(j + 2) % m];
                vertex_map[u]->isBoundary = true;
                if (j < r - 1) {
                    edge_map[pair<int, int>(u, v)]->face = newFace;
                    vertex_map[u]->edge = edge_map[pair<int, int>(u, v)];
                    edge_map[pair<int, int>(u, v)]->isBoundary = true;
                }
                if (j < r - 2) {
                    edge_map[pair<int, int>(u, v)]->next =
                        edge_map[pair<int, int>(v, w)];
                }
                if (j == r - 1) {
                    vertex_map[u]->edge = s_edge;
                }
                if (j == l) {
                    p_edge->next = edge_map[pair<int, int>(u, v)];
                }
                if (j == r - 2) {
                    edge_map[pair<int, int>(u, v)]->next = s_edge;
                }
            }
        }
    } else {
        for (int i = 0; i < m; ++i) {
            int u = vert_idx[i];
            int v = vert_idx[(i + 1) % m];
            int w = vert_idx[(i + 2) % m];
            vertex_map[u]->edge = edge_map[pair<int, int>(u, v)];
            edge_map[pair<int, int>(u, v)]->next =
                edge_map[pair<int, int>(v, w)];
            if (i == 0 && m > 2) {
                newFace =
                    new HalfEdgeFace(face_idx, edge_map[pair<int, int>(u, v)]);
                face_map[face_idx] = newFace;
            }
            edge_map[pair<int, int>(u, v)]->face = newFace;
            if (edge_map[pair<int, int>(u, v)]->face == nullptr) {
                edge_map[pair<int, int>(u, v)]->isBoundary = true;
                edge_map[pair<int, int>(v, u)]->isBoundary = true;
                vertex_map[u]->isBoundary = true;
                vertex_map[v]->isBoundary = true;
            }
        }
    }
    vertex_map.erase(idx);
    cout << "before" << endl;
    ComputeVertexNormal();
    cout << "end" << endl;
}

void Mesh::smooth(float lambda, int times) {
    unordered_map<int, HalfEdgeVertex *> newpos = vertex_map;
    for (int k = 0; k < times; ++k) {
        LaplaceBeltramiCompute();
        // int n = vertex_map.size();
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            int i = it->first;
            if (!vertex_map[i]->isBoundary) {
                newpos[i]->position =
                    vertex_map[i]->position + lambda * vertex_map[i]->dir;
                // cout<<newpos[j](0)<<" "<<newpos[j](1)<<"
                // "<<newpos[j](2)<<endl;
            }
        }
        for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
            int i = it->first;
            if (!vertex_map[i]->isBoundary) {
                vertex_map[i]->position = newpos[i]->position;
            }
        }
    }
    ComputeVertexNormal();
}

void Mesh::globalSmooth(int mode) {
    int boundry_count = 0;
    int index = 0;
    unordered_map<int, int> vertex_to_index;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (vertex_map[i]->isBoundary)
            ++boundry_count;
        else {
            vertex_to_index[i] = index;
            ++index;
        }
    }
    int sz = vertex_map.size() - boundry_count;
    Eigen::VectorXf delta_x = VectorXf::Zero(sz);
    Eigen::VectorXf delta_y = VectorXf::Zero(sz);
    Eigen::VectorXf delta_z = VectorXf::Zero(sz);
    SparseMatrix<float> L(sz, sz);

    vector<Triplet<float>> coefficients;
    index = 0;
    map<pair<int, int>, float> L_value;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int n = edge_set->size();
            for (int k = 0; k < n; ++k) {
                float wij = 1.0f / n;
                if (mode == CotangentWeight) {
                    HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
                    Vector3f right_vec =
                        vertex_map[i]->position -
                        edge_set->at(k)->next->vertex->position;
                    Vector3f left_vec =
                        vertex_map[i]->position - neighbor->vertex->position;
                    Vector3f left_vec_pair = neighbor->next->vertex->position -
                                             neighbor->vertex->position;
                    Vector3f right_vec_pair =
                        edge_set->at(k)->vertex->position -
                        edge_set->at(k)->next->vertex->position;
                    float cos_alpha = left_vec.dot(left_vec_pair);
                    float cos_beta = right_vec.dot(right_vec_pair);
                    float sin_alpha = left_vec.cross(left_vec_pair).norm();
                    float sin_beta = right_vec.cross(right_vec_pair).norm();
                    wij = cos_alpha / sin_alpha + cos_beta / sin_beta;
                }
                L_value[pair<int, int>(index, index)] += wij;
                if (edge_set->at(k)->vertex->isBoundary) {
                    delta_x(index) +=
                        uv_map.position[edge_set->at(k)->vertex->vertex_id](0) *
                        wij;
                    delta_y(index) +=
                        uv_map.position[edge_set->at(k)->vertex->vertex_id](1) *
                        wij;
                    delta_z(index) +=
                        uv_map.position[edge_set->at(k)->vertex->vertex_id](2) *
                        wij;
                } else {
                    int col =
                        vertex_to_index[edge_set->at(k)->vertex->vertex_id];
                    L_value[pair<int, int>(index, col)] -= wij;
                }
            }
            ++index;
        }
    }
    for (auto it = L_value.begin(); it != L_value.end(); ++it) {
        float val = it->second;
        coefficients.emplace_back(
            Triplet<float>(it->first.first, it->first.second, val));
    }
    L.setFromTriplets(coefficients.begin(), coefficients.end());
    SparseLU<SparseMatrix<float>> SolverSparse;
    SolverSparse.compute(L);
    VectorXf vx = SolverSparse.solve(delta_x);
    VectorXf vy = SolverSparse.solve(delta_y);
    VectorXf vz = SolverSparse.solve(delta_z);

    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            index = vertex_to_index[i];
            Vector3f newpos(vx(index), vy(index), vz(index));
            vertex_map[i]->position = newpos;
        } else {
            vertex_map[i]->position = uv_map.position[i];
        }
    }
    ComputeVertexNormal();
}

void Mesh::smooth(int level, bool is_global) {
    if (is_global)
        globalSmooth(CotangentWeight);
    else
        smooth(0.01, level);
}

vector<HalfEdgeVertex *> *Mesh::getMeshBoundry(int index) {
    vector<HalfEdgeVertex *> *vertex_set = new vector<HalfEdgeVertex *>();
    HalfEdgeVertex *vertex = vertex_map[index];
    do {
        HalfEdgeEdge *edge = vertex->edge;
        while (edge->face != NULL) {
            edge = edge->pair->next;
        }
        vertex = edge->vertex;
        vertex_set->emplace_back(vertex);
    } while (vertex != vertex_map[index]);
    return vertex_set;
}

void Mesh::getEdges(vector<EdgePair> &edge_pair) {
    unordered_set<EdgePair, edgePairHash> edge_set;
    for (auto &edge : edge_map) {
        EdgePair e(edge.second->vertex->vertex_id,
                   edge.second->next->vertex->vertex_id);
        if (edge_set.find(e) == edge_set.end()) {
            e.length = (vertex_map[e.u]->position - vertex_map[e.v]->position)
                           .lpNorm<1>();
            edge_set.insert(e);
            edge_pair.emplace_back(e);
        }
    }
}

void Mesh::getNeighbourEdges(vector<EdgePair> &edge_pair) {
    unordered_set<EdgePair, edgePairHash> edge_set;
    for (auto &edge : edge_map) {
        if (!edge.second->isBoundary && !edge.second->pair->isBoundary) {
            int u = edge.second->next->vertex->vertex_id;
            int v = edge.second->pair->next->vertex->vertex_id;
            EdgePair e(u, v);
            if (edge_set.find(e) == edge_set.end()) {
                e.length =
                    (vertex_map[e.u]->position - vertex_map[e.v]->position)
                        .lpNorm<1>();
                edge_set.insert(e);
                edge_pair.emplace_back(e);
            }
        }
    }
}

void Mesh::getUVMap(int mode) {
    vector<HalfEdgeVertex *> *vertex_set = nullptr;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (vertex_map[i]->isBoundary) {
            vertex_set = getMeshBoundry(i);
            break;
        }
    }
    if (!vertex_set) {
        cerr << "not support closed-mesh yet" << endl;
        return;
    }
    float boundryLen = 0.0f;
    vector<float> length;
    int n = vertex_set->size();
    for (int i = 0; i < n; ++i) {
        int cur_pos = i;
        int next_pos = (i + 1) % n;
        HalfEdgeVertex *v0 = vertex_set->at(cur_pos);
        HalfEdgeVertex *v1 = vertex_set->at(next_pos);

        float len = (v1->position - v0->position).norm();
        boundryLen += len;
        length.emplace_back(boundryLen);
    }
    float scale_value = 4.0f / boundryLen;
    int k = length.size();
    for (int i = 0; i < k; ++i) {
        int idx = vertex_set->at(i)->vertex_id;
        if (length[i] * scale_value <= 1.0f) {
            uv_map.position[idx] = {0.0f, length[i] * scale_value, 0.0f};
        } else if (length[i] * scale_value <= 2.0f) {
            uv_map.position[idx] = {length[i] * scale_value - 1.0f, 1.0f, 0.0f};
        } else if (length[i] * scale_value <= 3.0f) {
            uv_map.position[idx] = {1.0f, 3.0 - length[i] * scale_value, 0.0f};
        } else {
            uv_map.position[idx] = {4.0f - length[i] * scale_value, 0.0f, 0.0f};
        }
    }

    globalSmooth(mode);
}

void Mesh::LaplaceBeltramiCompute() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            float voronoi_area =
                voronoiAreaCompute(edge_set, vertex_map[i]->position);
            // cout<<voronoi_area<<endl;
            int n = edge_set->size();
            vertex_map[i]->curvate = 0.0f;
            Vector3f sum(0.0f, 0.0f, 0.0f);
            for (int k = 0; k < n; ++k) {
                Vector3f PQ =
                    edge_set->at(k)->vertex->position - vertex_map[i]->position;
                HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
                Vector3f right_vec = vertex_map[i]->position -
                                     edge_set->at(k)->next->vertex->position;
                Vector3f left_vec =
                    vertex_map[i]->position - neighbor->vertex->position;
                Vector3f left_vec_pair = neighbor->next->vertex->position -
                                         neighbor->vertex->position;
                Vector3f right_vec_pair =
                    edge_set->at(k)->vertex->position -
                    edge_set->at(k)->next->vertex->position;
                float cos_alpha = left_vec.dot(left_vec_pair);
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_alpha = left_vec.cross(left_vec_pair).norm();
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                sum += PQ * (cos_alpha / sin_alpha + cos_beta / sin_beta);
                // cout<<"alpha="<<tanf(alpha)<<",beta="<<tanf(beta)<<endl;
                vertex_map[i]->curvate +=
                    PQ.norm() * (cos_alpha / sin_alpha + cos_beta / sin_beta);
            }
            vertex_map[i]->curvate /= 2.0 * voronoi_area;
            vertex_map[i]->dir = sum; ///(4.0*voronoi_area);
                                      // cout<<obj.vertex_map[j]->curvate<<endl;
        }
    }
}

void Mesh::GaussBonnetCompute() {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            float voronoi_area =
                voronoiAreaCompute(edge_set, vertex_map[i]->position);
            // cout<<voronoi_area<<endl;
            int n = edge_set->size();
            float sum = 0.0f;
            for (int k = 0; k < n; ++k) {
                Vector3f left_vec =
                    edge_set->at(k)->vertex->position - vertex_map[i]->position;
                Vector3f right_vec = edge_set->at(k)->next->vertex->position -
                                     vertex_map[i]->position;
                // Vector3f PQ = edge_set->at(k)->vertex->position -
                // vertex_map[i]->position;
                float theta = acosf(left_vec.dot(right_vec) /
                                    (left_vec.norm() * right_vec.norm()));
                sum += theta;
            }
            vertex_map[i]->curvate = (2 * M_PI - sum) / voronoi_area;
        }
    }
}

bool circle(Vector3f &a, Vector3f &b, Vector3f &c, Vector3f &o) {
    // Check that bc is a "right turn" from ab.
    if ((b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y()) >
        0)
        return false;

    // Algorithm from O'Rourke 2ed p. 189.
    float A = b.x() - a.x();
    float B = b.y() - a.y();
    float C = c.x() - a.x();
    float D = c.y() - a.y();
    float E = A * (a.x() + b.x()) + B * (a.y() + b.y());
    float F = C * (a.x() + c.x()) + D * (a.y() + c.y());
    float G = 2 * (A * (c.y() - b.y()) - B * (c.x() - b.x()));

    if (G == 0)
        return false; // Points are co-linear.

    // Point o is the center of the circle.
    o.x() = (D * E - B * F) / G;
    o.y() = (A * F - C * E) / G;
    o.z() = 0.0f;

    return true;
}

void Mesh::generateVoronoi(Mesh *voronoi) {
    ComputeVertexNormal();
    std::map<Eigen::Vector3f, int, VectorCmp> vertex_set;
    int idx = 0;
    int face_idx = 0;
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int m = edge_set->size();
            if (m != 0) {
                vector<int> tmp;
                for (int j = m - 1; j >= 0; --j) {
                    HalfEdgeVertex *v = edge_set->at(j)->vertex;
                    int u_idx = ((j - 1) < 0) ? m - 1 : j - 1;
                    HalfEdgeVertex *u = edge_set->at(u_idx)->vertex;
                    Vector3f o;
                    int v_id;
                    if (circle(vertex_map[i]->position, u->position,
                               v->position, o)) {
                        if (vertex_set.find(o) == vertex_set.end()) {
                            voronoi->addVertex(idx, o);
                            v_id = idx;
                            ++idx;
                        } else {
                            v_id = vertex_set[o];
                        }
                        tmp.emplace_back(v_id);
                    }
                }
                voronoi->addFace(face_idx++, tmp);
            }
        }
    }
    voronoi->ComputeVertexNormal();
}

void Mesh::meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map) {
    ComputeVertexNormal();
    int n = vertex_map.size();
    if (n < 3)
        return;
    vector<Vector3f> new_vertex(n, Vector3f(0.0f, 0.0f, 0.0f));
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        if (!vertex_map[i]->isBoundary) {
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int m = edge_set->size();
            Vector3f gravity(0.0f, 0.0f, 0.0f);
            float S_sum = 0;
            for (int j = 0; j < m; ++j) {
                Vector3f A = vertex_map[i]->position;
                Vector3f B = edge_set->at(j)->vertex->position;
                Vector3f C = edge_set->at(j)->next->vertex->position;
                Vector3f tri_gravity = (A + B + C) / 3.0f;
                Vector3f c = B - A;
                Vector3f b = A - C;
                float S = b.cross(c).norm() / 2.0;
                gravity += S * tri_gravity;
                S_sum += S;
            }
            new_vertex[i] = gravity / S_sum;
        } else {
            new_vertex[i] = vertex_map[i]->position;
        }
    }
    points_map.clear();
    for (int i = 0; i < n; ++i) {
        if (points_map.find(new_vertex[i]) == points_map.end())
            points_map.insert(
                pair<Vector3f, int>(new_vertex[i], points_map.size()));
    }
}

void Mesh::scalePoints(int width, int height) {
    for (auto it = vertex_map.begin(); it != vertex_map.end(); ++it) {
        int i = it->first;
        vertex_map[i]->position(0) /= width;
        vertex_map[i]->position(1) /= height;
    }
}
