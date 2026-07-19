#include "stroke.h"
#include "logger/logger.h"
#include "macro.h"
#include "scene/scene.h"
#include "utils/sample_algorithm.h"

using namespace Eigen;
using namespace std;

namespace vernon {

Stroke::Stroke(Scene *sc) {
    scene = sc;
    radius = 0.1;
    string vert = vernon_base_dir + "Vernon/shaders/stroke.vert";
    string frag = vernon_base_dir + "Vernon/shaders/stroke.frag";
    faceShader.shaderInit(vert, frag);
    vert = vernon_base_dir + "Vernon/shaders/default_vertex.vert";
    frag = vernon_base_dir + "Vernon/shaders/default_vertex.frag";
    vertexShader.shaderInit(vert, frag);

    vertex_buffer.resize(60, 0.0);
    edge_index_buffer.resize(20, 0);
    for (int i = 0; i < 20; ++i) {
        edge_index_buffer[i] = i;
    }
}

void Stroke::setTargetObject(const std::shared_ptr<geometry::PolygonMesh> &obj) { mesh = obj; }

float Stroke::calculateWorldRadius(float scene_radius) {
    Vector3f p = scene->getCurrentCursorPos();

    Vector3f center_position = scene->NDCSpaceToWorldSpace(Vector3f(p.x(), p.y(), 0.0f));
    Vector3f realm_position = scene->NDCSpaceToWorldSpace(Vector3f(p.x() + scene_radius, p.y(), 0.0f));

    return (realm_position - center_position).norm();
}

void Stroke::strokeSampling(Eigen::Vector2f &pos) {
    if (!mesh) {
        return;
    }
    sample_points.emplace_back(pos);
    utils::downSampling(sample_points, 0.2);
    mesh_points.clear();
    mesh_faces.clear();
    mesh_vertices.clear();
    // boundry_vertex.clear();
    // get the first selected group and the first object in group id
    //    int group_id = *scene->getSelectedGroup().begin();
    //    int obj_id = *scene->getObjectInGroup(group_id).begin();
    //    mesh = dynamic_pointer_cast<PolygonMesh>(scene->getObject(obj_id));
}

void Stroke::strokePointDisplay() {
    vertexShader.shaderBind();
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    vertexShader.SetUniformLocation(camera->projection().data(), render::UniformType::Matrix4, 1, "projection");
    vertexShader.SetUniformLocation(model.data(), render::UniformType::Matrix4, 1, "model");
    vertexShader.SetUniformLocation(camera->view().data(), render::UniformType::Matrix4, 1, "view");
    Eigen::Vector3f red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(red.data(), render::UniformType::Vector3, 1, "color");
    // prepare mesh points buffer
    int point_size = mesh_points.size();
    mesh_points_buffer.resize(3 * point_size);
    vector<int> vertex_index;
    for (int i = 0; i < point_size; ++i) {
        mesh_points_buffer[i * 3] = mesh_points[i].x();
        mesh_points_buffer[i * 3 + 1] = mesh_points[i].y();
        mesh_points_buffer[i * 3 + 2] = mesh_points[i].z();
        vertex_index.emplace_back(i);
    }
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, mesh_points_buffer.size() * sizeof(GLfloat),
                                     mesh_points_buffer.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);

    unsigned int EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int), vertex_index.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINE_STRIP, vertex_index.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    vertexShader.shaderRelease();
}

void Stroke::strokeFaceDisplay() {
    vector<int> vert_index;
    std::vector<float> vertex_buffer;
    int seq_id = 0;
    for (auto it = mesh_faces.begin(); it != mesh_faces.end(); ++it) {
        int index = *it;
        unordered_map<int, geometry::HalfEdgeVertex *> vertex = mesh->getVertices();
        vector<int> vertex_index = mesh->getFaceVertices(index);
        int size = vertex_index.size();
        // cout<<"index="<<index<<", vert size="<<size<<endl;
        for (int i = 0; i < size; ++i) {
            vertex_buffer.emplace_back(vertex[vertex_index[i]]->position.x());
            vertex_buffer.emplace_back(vertex[vertex_index[i]]->position.y());
            vertex_buffer.emplace_back(vertex[vertex_index[i]]->position.z());
        }
        vert_index.emplace_back(seq_id);
        vert_index.emplace_back(seq_id + 1);
        vert_index.emplace_back(seq_id + 2);
        seq_id += 3;
    }
    faceShader.shaderBind();
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    faceShader.SetUniformLocation(camera->projection().data(), render::UniformType::Matrix4, 1, "projection");
    faceShader.SetUniformLocation(model.data(), render::UniformType::Matrix4, 1, "model");
    faceShader.SetUniformLocation(camera->view().data(), render::UniformType::Matrix4, 1, "view");
    Vector3f green(1.0f, 0.5f, 0.0f);
    faceShader.SetUniformLocation(green.data(), render::UniformType::Vector3, 1, "color");

    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat), vertex_buffer.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    unsigned int EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, vert_index.size() * sizeof(int), vert_index.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, vert_index.size(), GL_UNSIGNED_INT, 0);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    faceShader.shaderRelease();
}

void Stroke::strokeDisplay() {

    Vector3f centroid = scene->getCurrentCursorPos();
    Vector3f screen_pos(centroid.x(), centroid.y(), 1.0);

    Vector3f pos = scene->NDCSpaceToWorldSpace(Vector3f(centroid.x(), centroid.y(), 0.0));
    // cout<<pos<<endl;
    centroid = pos;
    geometry::NormalCoord coord;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    coord.n = camera->direction();
    coord.e1 = camera->u().normalized();
    coord.e2 = coord.n.cross(coord.e1);
    // geometry::FaceRayIntersection intersect;
    // if (mesh) {
    //     Vector3f position = scene->NDCSpaceToWorldSpace(screen_pos);
    //     Vector3f dir = (position - camera->position()).normalized();
    //     geometry::Ray3f ray(camera->position(), dir);
    //     mesh->rayIntersection(ray, intersect);
    //     if (intersect.is_hit) {
    //         radius = 0.1;
    //         centroid = ray.position() + intersect.t * ray.direction();
    //         coord.n = mesh->getFaces()[intersect.face_id]->normal;
    //         utils::SampleAlgorithm::LocalBasis(coord.n, coord.e1, coord.e2);
    //     }
    // }
    // if (!intersect.is_hit) {
    //     radius = calculateWorldRadius(0.1);
    // }
    float stride = M_PI / 10;
    for (int i = 0; i < 20; ++i) {
        float theta = i * stride;
        Vector3f vec = radius * coord.e2;
        Vector3f point = utils::rotateWithAxis(vec, coord.n, sin(theta), cos(theta));
        point += centroid;

        vertex_buffer[i * 3] = point.x();
        vertex_buffer[i * 3 + 1] = point.y();
        vertex_buffer[i * 3 + 2] = point.z();
    }

    vertexShader.shaderBind();
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    vertexShader.SetUniformLocation(camera->projection().data(), render::UniformType::Matrix4, 1, "projection");
    vertexShader.SetUniformLocation(model.data(), render::UniformType::Matrix4, 1, "model");
    vertexShader.SetUniformLocation(camera->view().data(), render::UniformType::Matrix4, 1, "view");
    Eigen::Vector3f red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(red.data(), render::UniformType::Vector3, 1, "color");

    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat), vertex_buffer.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);

    unsigned int EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, edge_index_buffer.size() * sizeof(int),
                                     edge_index_buffer.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_LINE_LOOP, edge_index_buffer.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);

    vertexShader.shaderRelease();
    //    if (sample_points.size() > 1) {
    //        strokePointDisplay();
    //        strokeFaceDisplay();
    //    }
}

void Stroke::strokeTerminate() {
    int ref_size = mesh_points.size();
    //    cout<<"terminate="<<ref_size<<",vertex="<<mesh_vertices.size()<<endl;
    //    for(auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
    //        float min_dist = std::numeric_limits<float>::max();
    //        float delta = 0.0;
    //        for(int i = 0; i < ref_size; ++i) {
    //            float dist = (mesh_points[i] - mesh->getVertices()[*it]->position).norm();
    //            min_dist = min_dist < dist ? min_dist : dist;
    //        }
    //        if (min_dist < radius) {
    //            delta = radius - min_dist;
    //        }
    //        mesh->getVertices()[*it]->position = mesh->getVertices()[*it]->position + delta *
    //        scene->getCamera().direction;
    //    }
    //    if (mesh)
    //        mesh->meshUpdate();

    sample_points.clear();
    mesh_points.clear();
    mesh_faces.clear();
    //     mesh_vertices.clear();
    //     boundry_vertex.clear();
}

Stroke::~Stroke() {
    cout << "before reset curve " << mesh.use_count() << endl;
    curve.reset();
    cout << "end reset curve " << mesh.use_count() << endl;
}

SubdivisionStroke::SubdivisionStroke(Scene *sc) : Stroke(sc) {}

void SubdivisionStroke::strokeDisplay() { Stroke::strokeDisplay(); }

void SubdivisionStroke::strokeSampling(Eigen::Vector2f &pos) {
    Stroke::strokeSampling(pos);
    //    if (sample_points.size() > 1) {
    //        mesh->localSubdivision(mesh_faces, boundry_vertex);
    //    }
}

void SubdivisionStroke::strokeTerminate() {}

RelaxationStroke::RelaxationStroke(Scene *sc) : Stroke(sc) {}

void RelaxationStroke::strokeDisplay() {}

void RelaxationStroke::strokeSampling(Eigen::Vector2f &pos) {}

void RelaxationStroke::strokeTerminate() {}

MoveStroke::MoveStroke(Scene *sc) : Stroke(sc) {}

void MoveStroke::strokeDisplay() {}

void MoveStroke::strokeSampling(Eigen::Vector2f &pos) {}

void MoveStroke::strokeTerminate() {}

ExtrusionStroke::ExtrusionStroke(Scene *sc) : Stroke(sc) {}

void ExtrusionStroke::strokeDisplay() {}

void ExtrusionStroke::strokeSampling(Eigen::Vector2f &pos) {}

void ExtrusionStroke::strokeTerminate() {}

ReliefStroke::ReliefStroke(Scene *sc) : Stroke(sc) {}

void ReliefStroke::strokeDisplay() {}

void ReliefStroke::strokeSampling(Eigen::Vector2f &pos) {}

void ReliefStroke::strokeTerminate() {}

EngraveStroke::EngraveStroke(Scene *sc) : ShadingStroke(sc) {}

void EngraveStroke::strokeDisplay() { ShadingStroke::strokeDisplay(); }

void EngraveStroke::strokeSampling(Eigen::Vector2f &pos) {
    if (!mesh) {
        return;
    }
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    sample_points.emplace_back(pos);
    utils::downSampling(sample_points, 0.2);
    mesh_points.clear();
    mesh_faces.clear();
    mesh_vertices.clear();
    stroke_face_index.clear();
    stroke_local_coord.clear();
    // boundry_vertex.clear();
    if (sample_points.size() > 1) {
        curve.reset(new geometry::Curve(sample_points));
        vector<Vector3f> inter_points = curve->cubicSpineFit();
        for (auto &p : inter_points) {

            Vector3f position = scene->NDCSpaceToWorldSpace(Vector3f(p.x(), p.y(), 1.0f));
            Vector3f dir = (position - camera->position()).normalized();

            geometry::Ray3f ray(camera->position(), dir);
            // geometry::FaceRayIntersection intersect;
            // mesh->rayIntersection(ray, intersect);
            // if (intersect.is_hit) {
            //     mesh_points.emplace_back(ray.position() + intersect.t * ray.direction());
            //     mesh_faces.insert(intersect.face_id);
            //     stroke_face_index.emplace_back(intersect.face_id);
            // }
            strokeParameterize();
        }
    }
}

void EngraveStroke::strokeTerminate() {
    Stroke::strokeTerminate();
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
        if (uvValid(stroke_local_coord[*it].uv)) {
            float v = radius - stroke_local_coord[*it].uv.y();
            mesh->getVertices()[*it]->position -= v * camera->direction();
            // mesh->getVertices()[*it]->position -= v * mesh->getVertices()[*it]->normal;
        }
    }
    if (mesh)
        mesh->meshUpdate();
    stroke_face_index.clear();
    stroke_local_coord.clear();
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    if (mesh)
        mesh.reset();
}

CreaseStroke::CreaseStroke(Scene *sc) : Stroke(sc) {}

void CreaseStroke::strokeDisplay() {}

void CreaseStroke::strokeSampling(Eigen::Vector2f &pos) {}

void CreaseStroke::strokeTerminate() {}

SmoothStroke::SmoothStroke(Scene *sc) : Stroke(sc) {}

void SmoothStroke::strokeDisplay() {}

void SmoothStroke::strokeSampling(Eigen::Vector2f &pos) {}

void SmoothStroke::strokeTerminate() {}

FlattenStroke::FlattenStroke(Scene *sc) : Stroke(sc) {}

void FlattenStroke::strokeDisplay() {}

void FlattenStroke::strokeSampling(Eigen::Vector2f &pos) {}

void FlattenStroke::strokeTerminate() {}

ShadingStroke::ShadingStroke(Scene *sc) : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

ShadingStroke::ShadingStroke(Scene *sc, const std::string &tex_path) : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

ShadingStroke::ShadingStroke(Scene *sc, const Eigen::Vector3f &color) : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

void ShadingStroke::strokeSampling(Eigen::Vector2f &pos) {
    if (!mesh)
        return;
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    sample_points.emplace_back(pos);
    utils::downSampling(sample_points, 0.2);
    mesh_points.clear();
    mesh_faces.clear();
    mesh_vertices.clear();
    stroke_face_index.clear();
    stroke_local_coord.clear();
    // boundry_vertex.clear();
    if (sample_points.size() > 1) {
        curve.reset(new geometry::Curve(sample_points));
        vector<Vector3f> inter_points = curve->cubicSpineFit();
        for (auto &p : inter_points) {
            Vector3f position = scene->NDCSpaceToWorldSpace(Eigen::Vector3f(p.x(), p.y(), 1.0f));
            Vector3f dir = (position - camera->position()).normalized();

            geometry::Ray3f ray(camera->position(), dir);
            // Fixme: change texture in material
            // mesh->setExternalTexture(texture);
            // geometry::FaceRayIntersection intersect;
            // mesh->rayIntersection(ray, intersect);
            // if (intersect.is_hit) {
            //     mesh_points.emplace_back(ray.position() + intersect.t * ray.direction());
            //     mesh_faces.insert(intersect.face_id);
            //     stroke_face_index.emplace_back(intersect.face_id);
            // }
            strokeParameterize();
        }
    }
}

void ShadingStroke::updateParameterization(unordered_map<int, bool> &boundry_vertex) {
    unordered_map<int, geometry::HalfEdgeVertex *> &vertices = mesh->getVertices();
    unordered_map<int, bool> vertex_boundry;
    unordered_map<int, int> counters;
    float epi = 0.0001;
    float stop = true;
    for (auto it = boundry_vertex.begin(); it != boundry_vertex.end(); ++it) {
        if (it->second) {
            stop = false;
            std::vector<geometry::HalfEdgeEdge *> adj_edge = mesh->getAdjacentEdge(it->first);
            int size = adj_edge.size();
            for (int i = 0; i < size; ++i) {
                int adj_vert = adj_edge.at(i)->vertex->vertex_id;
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
        std::vector<geometry::HalfEdgeEdge *> adj_edge = mesh->getAdjacentEdge(it->first);
        int size = adj_edge.size();
        stroke_local_coord[it->first].local_coord.n = vertices[it->first]->normal;
        stroke_local_coord[it->first].local_coord.e1 = Vector3f::Zero();
        stroke_local_coord[it->first].uv = Vector2f::Zero();
        int count = counters[it->first];
        for (int i = 0; i < size; ++i) {
            int adj_vert = adj_edge.at(i)->vertex->vertex_id;
            if (mesh_vertices.find(adj_vert) != mesh_vertices.end()) {
                ++count;
                Vector3f dir = vertices[it->first]->position - vertices[adj_vert]->position;
                float weight = 1.0 / (dir.norm() + epi);
                Vector3f proj = utils::projection(vertices[adj_vert]->normal, dir);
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
                auto tmp_coord = geometry::NormalCoord::rotationToNormal(stroke_local_coord[adj_vert].local_coord,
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
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    if (mesh && points_size) {
        // {e1, e2, n} as a basis of surface
        // cout<<"stroke param start: "<<points_size << endl;
        unordered_map<int, int> min_dist_vert;

        vector<geometry::ExponentialMap> exp_map(points_size);
        unordered_map<int, geometry::HalfEdgeFace *> &faces = mesh->getFaces();
        unordered_map<int, geometry::HalfEdgeVertex *> &vertices = mesh->getVertices();
        Vector3f dir(Vector3f::Zero());
        for (int i = 0; i < points_size; ++i) {
            exp_map[i].local_coord.n = faces[stroke_face_index[i]]->normal;
            if (i == 0 && i + 1 < points_size) {
                dir = mesh_points[i + 1] - mesh_points[i];
                exp_map[i].local_coord.e1 = utils::projection(exp_map[i].local_coord.n, dir).normalized();
            } else if (i > 0 && i + 1 < points_size) {
                dir = mesh_points[i + 1] - mesh_points[i];
                Vector3f proj_forward = utils::projection(exp_map[i].local_coord.n, dir);
                dir = mesh_points[i] - mesh_points[i - 1];
                Vector3f proj_backward = utils::projection(exp_map[i].local_coord.n, dir);
                exp_map[i].local_coord.e1 = (proj_forward + proj_backward).normalized();
            } else if (i == points_size - 1 && i - 1 >= 0) {
                dir = mesh_points[i] - mesh_points[i - 1];
                exp_map[i].local_coord.e1 = utils::projection(exp_map[i].local_coord.n, dir).normalized();
            } else if (points_size == 1) {
                dir = -camera->u();
                exp_map[i].local_coord.e1 = utils::projection(exp_map[i].local_coord.n, dir).normalized();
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
            geometry::NormalCoord &coord = exp_map[nearest_point].local_coord;
            Vector3f proj = utils::projection(coord.n, dist_vec);
            Vector3f tangent = proj * dist_vec.norm() / proj.norm();
            stroke_local_coord[*it].uv = exp_map[nearest_point].uv + coord.uv(tangent);
            // cout<<"uv="<<stroke_local_coord[*it].uv<<endl;
            stroke_local_coord[*it].local_coord = geometry::NormalCoord::rotationToNormal(coord, vertices[*it]->normal);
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
    // Fixme: change to legal usgae
    // texture.generateTexture(GL_REPEAT);
}

void ShadingStroke::drawTexture() {
    if (mesh) {
        // geometry::PolygonMesh *uv_mapping = mesh->getUVMap();
        // if (!uv_mapping) {
        //     VLogging.getLogger("ShadingStroke").VError("please first generate UV");
        //     return;
        // }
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
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    std::shared_ptr<Camera> camera = scene->getActiveCamera();
    vertexShader.SetUniformLocation(camera->projection().data(), render::UniformType::Matrix4, 1, "projection");
    vertexShader.SetUniformLocation(model.data(), render::UniformType::Matrix4, 1, "model");
    vertexShader.SetUniformLocation(camera->view().data(), render::UniformType::Matrix4, 1, "view");
    Eigen::Vector3f red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(red.data(), render::UniformType::Vector3, 1, "color");
    // prepare mesh points buffer
    int point_size = mesh_vertices.size();
    mesh_points_buffer.resize(3 * point_size);
    vector<int> vertex_index;
    int i = 0;
    unordered_map<int, geometry::HalfEdgeVertex *> &vertices = mesh->getVertices();
    for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
        if (uvValid(stroke_local_coord[*it].uv)) {
            mesh_points_buffer[i * 3] = vertices[*it]->position.x();
            mesh_points_buffer[i * 3 + 1] = vertices[*it]->position.y();
            mesh_points_buffer[i * 3 + 2] = vertices[*it]->position.z();
            vertex_index.emplace_back(i);
            ++i;
        }
    }

    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, 3 * vertex_index.size() * sizeof(GLfloat),
                                     mesh_points_buffer.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);

    unsigned int EBO;
    VernonOpenGLBackend.glGenBuffers(1, &EBO);
    VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int), vertex_index.data(),
                                     GL_STATIC_DRAW);
    VernonOpenGLBackend.glDrawElements(GL_POINTS, vertex_index.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    vertexShader.shaderRelease();
}

void ShadingStroke::strokeDisplay() {
    Stroke::strokeDisplay();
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
}

ShadingStroke::~ShadingStroke() { cout << "shading stroke desconstruct" << endl; }

} // namespace vernon
