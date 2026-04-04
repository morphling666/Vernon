#include "scene/scene.h"
using namespace Eigen;
using namespace std;

namespace vernon {

ShadingStroke::ShadingStroke(Scene *sc) : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

ShadingStroke::ShadingStroke(Scene *sc, const std::string &tex_path) : Stroke(sc), texture(tex_path, COLOR_TEXTURE) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

ShadingStroke::ShadingStroke(Scene *sc, const Color &color) : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

void ShadingStroke::strokeSampling(Eigen::Vector2f &pos) {
    if (!scene->getSelectedObject().size()) {
        return;
    }
    sample_points.emplace_back(pos);
    downSampling(sample_points, 0.2);
    mesh_points.clear();
    mesh_faces.clear();
    mesh_vertices.clear();
    stroke_face_index.clear();
    stroke_local_coord.clear();
    // boundry_vertex.clear();
    if (sample_points.size() > 1) {
        curve.reset(new Curve(sample_points));
        vector<Vector3f> inter_points = curve->cubicSpineFit();
        for (auto &p : inter_points) {
            glm::vec4 screen_pos(p.x(), p.y(), 1.0f, 1.0f);
            // cout<<"p="<<p.x()<<", "<<p.y()<<endl;
            glm::vec4 world_pos = glm::inverse(scene->getProjection() * scene->getView()) * screen_pos;

            Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w, world_pos.z / world_pos.w);
            Vector3f dir = (position - scene->getCamera().position).normalized();

            Ray ray(scene->getCamera().position, dir);
            mesh = dynamic_pointer_cast<PolygonMesh>(scene->getSelectedObject()[0]);
            mesh->setExternalTexture(texture);
            MeshIntersection intersect = mesh->rayIntersectWithMesh(ray);
            if (intersect.is_hit) {
                mesh_points.emplace_back(intersect.hit_pos);
                mesh_faces.insert(intersect.face_index);
                stroke_face_index.emplace_back(intersect.face_index);
            }
            strokeParameterize();
        }
    }
}

void ShadingStroke::updateParameterization(unordered_map<int, bool> &boundry_vertex) {
    unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
    unordered_map<int, bool> vertex_boundry;
    unordered_map<int, int> counters;
    float epi = 0.0001;
    float stop = true;
    for (auto it = boundry_vertex.begin(); it != boundry_vertex.end(); ++it) {
        if (it->second) {
            stop = false;
            unique_ptr<vector<HalfEdgeEdge *>> adj_edge = mesh->getAdjacentEdge(it->first);
            int size = adj_edge->size();
            for (int i = 0; i < size; ++i) {
                int adj_vert = adj_edge->at(i)->vertex->vertex_id;
                if (mesh_vertices.find(adj_vert) == mesh_vertices.end()) {
                    vertex_boundry[adj_vert] = true;
                    counters[adj_vert] = 0;
                    // mesh_vertices.insert(adj_vert);
                }
            }
        }
    }
    if (stop)
        return;
    for (auto it = vertex_boundry.begin(); it != vertex_boundry.end(); ++it) {
        unique_ptr<vector<HalfEdgeEdge *>> adj_edge = mesh->getAdjacentEdge(it->first);
        int size = adj_edge->size();
        stroke_local_coord[it->first].local_coord.n = vertices[it->first]->normal;
        stroke_local_coord[it->first].local_coord.e1 = Vector3f::Zero();
        stroke_local_coord[it->first].uv = Vector2f::Zero();
        int count = counters[it->first];
        for (int i = 0; i < size; ++i) {
            int adj_vert = adj_edge->at(i)->vertex->vertex_id;
            if (mesh_vertices.find(adj_vert) != mesh_vertices.end()) {
                ++count;
                Vector3f dir = vertices[it->first]->position - vertices[adj_vert]->position;
                float weight = 1.0 / (dir.norm() + epi);
                Vector3f proj = projection(vertices[adj_vert]->normal, dir);
                Vector3f tangent = proj * dir.norm() / proj.norm();
                Vector2f uv = stroke_local_coord[adj_vert].local_coord.uv(tangent);
                // stroke_local_coord[it->first].uv += weight * (stroke_local_coord[adj_vert].uv + uv);
                stroke_local_coord[it->first].uv += (stroke_local_coord[adj_vert].uv + uv);
                //                cout<<"uv left="<<stroke_local_coord[adj_vert].uv <<endl;
                //                cout<<"uv right="<<uv<<endl;
                //                cout<<"e1="<<stroke_local_coord[adj_vert].local_coord.e1<<endl;
                //                cout<<"e2="<<stroke_local_coord[adj_vert].local_coord.e2<<endl;
                //                cout<<"n="<<stroke_local_coord[adj_vert].local_coord.n<<endl;
                //                cout<<"local uv="<<stroke_local_coord[adj_vert].uv<<endl;
                NormalCoord tmp_coord = NormalCoord::rotationToNormal(stroke_local_coord[adj_vert].local_coord,
                                                                      vertices[it->first]->normal);
                // stroke_local_coord[it->first].local_coord.e1 += weight * tmp_coord.e1;
                stroke_local_coord[it->first].local_coord.e1 += tmp_coord.e1;
            }
        }
        counters[it->first] = count;
        if (!count)
            continue;
        stroke_local_coord[it->first].uv /= count;
        stroke_local_coord[it->first].local_coord.e1 =
            (stroke_local_coord[it->first].local_coord.e1 / count).normalized();
        // cout<<"weighted uv="<<stroke_local_coord[it->first].uv<<endl;
        if (!uvValid(stroke_local_coord[it->first].uv)) {
            // cout<<"invalid weighted uv="<<stroke_local_coord[it->first].uv<<"count="<<count<<endl;
            boundry_vertex[it->first] = false;
        }
        stroke_local_coord[it->first].local_coord.e1.normalize();
        stroke_local_coord[it->first].local_coord.e2 =
            vertices[it->first]->normal.cross(stroke_local_coord[it->first].local_coord.e1);
    }
    for (auto it = vertex_boundry.begin(); it != vertex_boundry.end(); ++it) {
        if (counters[it->first])
            mesh_vertices.insert(it->first);
    }
    updateParameterization(vertex_boundry);
}

void ShadingStroke::strokeParameterize() {
    int points_size = mesh_points.size();
    if (mesh && points_size) {
        // {e1, e2, n} as a basis of surface
        // cout<<"stroke param start: "<<points_size << endl;
        unordered_map<int, int> min_dist_vert;

        vector<ExponentialMap> exp_map(points_size);
        unordered_map<int, HalfEdgeFace *> &faces = mesh->getFaces();
        unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
        Vector3f dir(Vector3f::Zero());
        for (int i = 0; i < points_size; ++i) {
            exp_map[i].local_coord.n = faces[stroke_face_index[i]]->normal;
            if (i == 0 && i + 1 < points_size) {
                dir = mesh_points[i + 1] - mesh_points[i];
                exp_map[i].local_coord.e1 = projection(exp_map[i].local_coord.n, dir).normalized();
            } else if (i > 0 && i + 1 < points_size) {
                dir = mesh_points[i + 1] - mesh_points[i];
                Vector3f proj_forward = projection(exp_map[i].local_coord.n, dir);
                dir = mesh_points[i] - mesh_points[i - 1];
                Vector3f proj_backward = projection(exp_map[i].local_coord.n, dir);
                exp_map[i].local_coord.e1 = (proj_forward + proj_backward).normalized();
            } else if (i == points_size - 1 && i - 1 >= 0) {
                dir = mesh_points[i] - mesh_points[i - 1];
                exp_map[i].local_coord.e1 = projection(exp_map[i].local_coord.n, dir).normalized();
            } else if (points_size == 1) {
                dir = -scene->getCamera().u;
                exp_map[i].local_coord.e1 = projection(exp_map[i].local_coord.n, dir).normalized();
            }
            exp_map[i].uv(1) = 0.0;
            if (i == 0) {
                exp_map[i].uv(0) = 0.0;
            } else if (i > 0) {
                exp_map[i].uv(0) = exp_map[i - 1].uv(0) + (mesh_points[i] - mesh_points[i - 1]).norm();
            }
            exp_map[i].local_coord.e2 = exp_map[i].local_coord.n.cross(exp_map[i].local_coord.e1);
            vector<int> &vert_ids = mesh->getFaceVertices(stroke_face_index[i]);
            for (auto &v : vert_ids) {
                mesh_vertices.insert(v);
            }
        }
        // <vertex_id, can_be_extended> key-value
        u_range(0) = -radius;
        u_range(1) = exp_map[points_size - 1].uv(0) + radius;
        v_range(0) = -radius;
        v_range(1) = radius;
        unordered_map<int, bool> boundry_vertex;
        for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
            float min_dist = std::numeric_limits<float>::max();
            for (int i = 0; i < points_size; ++i) {
                float dist = (mesh_points[i] - vertices[*it]->position).norm();
                if (dist < min_dist) {
                    min_dist = dist;
                    min_dist_vert[*it] = i;
                }
            }
            int nearest_point = min_dist_vert[*it];
            Vector3f dist_vec = vertices[*it]->position - mesh_points[nearest_point];
            NormalCoord coord = exp_map[nearest_point].local_coord;
            Vector3f proj = projection(coord.n, dist_vec);
            Vector3f tangent = proj * dist_vec.norm() / proj.norm();
            stroke_local_coord[*it].uv = exp_map[nearest_point].uv + coord.uv(tangent);
            // cout<<"uv="<<stroke_local_coord[*it].uv<<endl;
            stroke_local_coord[*it].local_coord = NormalCoord::rotationToNormal(coord, vertices[*it]->normal);
            // cout<<"uv="<<stroke_local_coord[*it].uv<<endl;
            if (uvValid(stroke_local_coord[*it].uv))
                boundry_vertex[*it] = true;
            else
                boundry_vertex[*it] = false;
        }
        updateParameterization(boundry_vertex);
        float u_length = u_range(1) - u_range(0);
        float v_length = v_range(1) - v_range(0);
        // cout<<"width="<<u_range<<",v_length="<<v_range<<endl;
        for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
            if (uvValid(stroke_local_coord[*it].uv)) {
                float u = (stroke_local_coord[*it].uv.x() - u_range(0)) / v_length;
                float v = (stroke_local_coord[*it].uv.y() - v_range(0)) / v_length;
                vertices[*it]->tex.x() = u;
                vertices[*it]->tex.y() = v;
            }
        }
        mesh->updateVertexTexCoord(vertices);
    }
}

bool ShadingStroke::uvValid(Eigen::Vector2f &uv) {
    if (std::isinf(uv(0)) || std::isinf(uv(1)))
        return false;
    if (std::isnan(uv(0)) || std::isnan(uv(1)))
        return false;
    if (uv(0) < u_range(0) || uv(0) > u_range(1))
        return false;
    if (uv(1) < v_range(0) || uv(1) > v_range(1))
        return false;
    return true;
}

void ShadingStroke::display_valid_region() {
    vertexShader.shaderBind();
    glm::mat4x4 projection = scene->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = scene->getView();
    vertexShader.SetUniformLocation(glm::value_ptr(projection), UniformType::Matrix4, 1, "projection");
    vertexShader.SetUniformLocation(glm::value_ptr(model), UniformType::Matrix4, 1, "model");
    vertexShader.SetUniformLocation(glm::value_ptr(view), UniformType::Matrix4, 1, "view");
    glm::vec3 red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(glm::value_ptr(red), UniformType::Vector3, 1, "color");
    // prepare mesh points buffer
    int point_size = mesh_vertices.size();
    mesh_points_buffer.resize(3 * point_size);
    vector<int> vertex_index;
    int i = 0;
    unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
    for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
        if (uvValid(stroke_local_coord[*it].uv)) {
            mesh_points_buffer[i * 3] = vertices[*it]->position.x();
            mesh_points_buffer[i * 3 + 1] = vertices[*it]->position.y();
            mesh_points_buffer[i * 3 + 2] = vertices[*it]->position.z();
            vertex_index.emplace_back(i);
            ++i;
        }
    }

    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, 3 * vertex_index.size() * sizeof(GLfloat), mesh_points_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    glEnableVertexAttribArray(0);

    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int), vertex_index.data(), GL_STATIC_DRAW);
    glDrawElements(GL_POINTS, vertex_index.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    vertexShader.shaderRelease();
}

void ShadingStroke::strokeDisplay() {
    if (sample_points.size() > 1) {
        // strokePointDisplay();
        // strokeFaceDisplay();
        // display_valid_region();
    }
}

void ShadingStroke::strokeTerminate() {
    Stroke::strokeTerminate();
    stroke_face_index.clear();
    stroke_local_coord.clear();
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    //    if (mesh)
    //        mesh.reset();
}

ShadingStroke::~ShadingStroke() { Stroke::~Stroke(); }

} // namespace vernon
