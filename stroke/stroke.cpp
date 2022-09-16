#include "Scene.h"
using namespace Eigen;
using namespace std;

namespace Vernon {


Stroke::Stroke(Scene *sc) {
    scene = sc;
    radius = 0.1;
    QString shader_base_dir(VERNON_BASE_DIR);
    QString vert = shader_base_dir + "shaders/stroke.vert";
    QString frag = shader_base_dir + "shaders/stroke.frag";
    faceShader.shaderInit(vert, frag);
    vert = shader_base_dir + "shaders/default_vertex.vert";
    frag = shader_base_dir + "shaders/default_vertex.frag";
    vertexShader.shaderInit(vert, frag);
}

void Stroke::strokeSampling(Eigen::Vector2f &pos) {
    if(!scene->getSelectedObject().size()) {
        return;
    }
    sample_points.emplace_back(pos);
    downSampling(sample_points, 0.2);
    mesh_points.clear();
    mesh_faces.clear();
    mesh_vertices.clear();
    // boundry_vertex.clear();
    if (sample_points.size() > 1) {
        curve.reset(new Curve(sample_points));
//        vector<Vector3f> inter_points = curve->cubicSpineFit();
//        //downSampling(inter_points, 0.5);
//        for(auto &p: inter_points) {
//            glm::vec4 screen_pos(p.x(), p.y(), 1.0f, 1.0f);
//            //cout<<"p="<<p.x()<<", "<<p.y()<<endl;
//            glm::vec4 world_pos = glm::inverse(scene->getProjection() * scene->getView()) * screen_pos;

//            Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
//                              world_pos.z / world_pos.w);
//            Vector3f dir = (position - scene->getCamera().position).normalized();

//            Ray ray(scene->getCamera().position, dir);
//            mesh = dynamic_pointer_cast<PolygonMesh>(scene->getSelectedObject()[0]);
//            MeshIntersection intersect = mesh->rayIntersectWithMesh(ray);
//            if (intersect.is_hit) {
//                mesh_points.emplace_back(intersect.hit_pos);
//                //mesh->getNeighbourFaceRegion(mesh_faces, boundry_vertex, intersect.face_index, intersect.hit_pos, radius);
//                mesh->getNeighbourFaceRegion(mesh_faces, mesh_vertices, intersect.face_index, intersect.hit_pos, radius);
//                //cout<<"region index="<<intersect.face_index<<endl;
//            }
//        }
    }
}

void Stroke::strokePointDisplay() {
    vertexShader.shaderBind();
    glm::mat4x4 projection = scene->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = scene->getView();
    vertexShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    vertexShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    vertexShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    glm::vec3 red(1.0f, 0.0f, 0.0f);
    vertexShader.SetUniformLocation(glm::value_ptr(red), VECTOR3, 1, "color");
    //prepare mesh points buffer
    int point_size = mesh_points.size();
    mesh_points_buffer.resize(3 * point_size);
    vector<int> vertex_index;
    for (int i = 0; i < point_size; ++i) {
        mesh_points_buffer[i * 3] = mesh_points[i].x();
        mesh_points_buffer[i * 3 + 1] = mesh_points[i].y();
        mesh_points_buffer[i * 3 + 2] = mesh_points[i].z();
        vertex_index.emplace_back(i);
    }
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, mesh_points_buffer.size() * sizeof(GLfloat),
                 mesh_points_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);

    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    glBufferData(GL_ELEMENT_ARRAY_BUFFER, vertex_index.size() * sizeof(int),
                 vertex_index.data(), GL_STATIC_DRAW);
    glDrawElements(GL_LINE_STRIP, vertex_index.size(), GL_UNSIGNED_INT, 0);
    // glDrawArrays(GL_POINTS, 0, vertex_data.size() / 3);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    vertexShader.shaderRelease();
}

void Stroke::strokeFaceDisplay() {
    vector<int> vert_index;
    std::vector<float> vertex_buffer;
    int seq_id = 0;
    for(auto it = mesh_faces.begin(); it != mesh_faces.end(); ++it) {
        int index = *it;
        unordered_map<int, HalfEdgeVertex *> vertex = mesh->getVertices();
        vector<int> vertex_index = mesh->getFaceVertices(index);
        int size = vertex_index.size();
        //cout<<"index="<<index<<", vert size="<<size<<endl;
        for(int i = 0; i < size; ++i) {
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
    glm::mat4x4 projection = scene->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = scene->getView();
    faceShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    faceShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    faceShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    glm::vec3 green(1.0f, 0.5f, 0.0f);
    faceShader.SetUniformLocation(glm::value_ptr(green), VECTOR3, 1, "color");


    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, vertex_buffer.size() * sizeof(GLfloat),
                 vertex_buffer.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    glEnableVertexAttribArray(0);
    unsigned int EBO;
    glGenBuffers(1, &EBO);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    glBufferData(GL_ELEMENT_ARRAY_BUFFER, vert_index.size() * sizeof(int),
                 vert_index.data(), GL_STATIC_DRAW);
    glDrawElements(GL_TRIANGLES, vert_index.size(), GL_UNSIGNED_INT, 0);
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    glDeleteBuffers(1, &EBO);
    faceShader.shaderRelease();
}

void Stroke::strokeDisplay() {
    if (sample_points.size() > 1) {
        //strokePointDisplay();
        strokeFaceDisplay();
    }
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
//        mesh->getVertices()[*it]->position = mesh->getVertices()[*it]->position + delta * scene->getCamera().direction;
//    }
//    if (mesh)
//        mesh->meshUpdate();

    sample_points.clear();
    mesh_points.clear();
    mesh_faces.clear();
    mesh_vertices.clear();
    // boundry_vertex.clear();
}

SubdivisionStroke::SubdivisionStroke(Scene *sc)
   : Stroke(sc) {

}

void SubdivisionStroke::strokeDisplay() {
    Stroke::strokeDisplay();
}

void SubdivisionStroke::strokeSampling(Eigen::Vector2f &pos) {
    Stroke::strokeSampling(pos);
//    if (sample_points.size() > 1) {
//        mesh->localSubdivision(mesh_faces, boundry_vertex);
//    }
}

RelaxationStroke::RelaxationStroke(Scene *sc)
    : Stroke(sc) {

}

void RelaxationStroke::strokeDisplay() {}
void RelaxationStroke::apply() {}


MoveStroke::MoveStroke(Scene *sc)
    : Stroke(sc) {

}

void MoveStroke::strokeDisplay() {

}

void MoveStroke::apply() {

}

ExtrusionStroke::ExtrusionStroke(Scene *sc)
    : Stroke(sc) {

}

void ExtrusionStroke::strokeDisplay() {
    curve->renderCurve();
}

void ExtrusionStroke::apply() {}

ReliefStroke::ReliefStroke(Scene *sc)
    : Stroke(sc) {

}

void ReliefStroke::strokeDisplay() {}

void ReliefStroke::apply() {}

EngraveStroke::EngraveStroke(Scene *sc)
    : SubdivisionStroke(sc) {

}

void EngraveStroke::strokeSampling(Eigen::Vector2f &pos) {
    Stroke::strokeSampling(pos);
    if (sample_points.size() > 1) {

    }
}

CreaseStroke::CreaseStroke(Scene *sc)
    : Stroke(sc) {

}

void CreaseStroke::strokeDisplay() {}

void CreaseStroke::apply() {}

SmoothStroke::SmoothStroke(Scene *sc)
    : Stroke(sc) {

}

void SmoothStroke::strokeDisplay() {}

void SmoothStroke::apply() {}

FlattenStroke::FlattenStroke(Scene *sc)
    : Stroke(sc) {

}

void FlattenStroke::strokeDisplay() {}

void FlattenStroke::apply() {}

ShadingStroke::ShadingStroke(Scene *sc)
    : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

ShadingStroke::ShadingStroke(Scene *sc, const std::string &tex_path)
    : Stroke(sc), texture(tex_path, COLOR_TEXTURE) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

ShadingStroke::ShadingStroke(Scene *sc, const Color &color)
    : Stroke(sc) {
    u_range.x() = std::numeric_limits<float>::max();
    u_range.y() = -std::numeric_limits<float>::max();
    v_range.x() = std::numeric_limits<float>::max();
    v_range.y() = -std::numeric_limits<float>::max();
    radius = 0.1;
}

void ShadingStroke::strokeSampling(Eigen::Vector2f &pos) {
    if(!scene->getSelectedObject().size()) {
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
        for(auto &p: inter_points) {
            glm::vec4 screen_pos(p.x(), p.y(), 1.0f, 1.0f);
            //cout<<"p="<<p.x()<<", "<<p.y()<<endl;
            glm::vec4 world_pos = glm::inverse(scene->getProjection() * scene->getView()) * screen_pos;

            Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
                              world_pos.z / world_pos.w);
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
    cout<<"stroke param iter"<<endl;
     unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
     unordered_map<int, bool> vertex_boundry;
     float epi = 0.0001;
     float stop = true;
    for (auto it = boundry_vertex.begin(); it != boundry_vertex.end(); ++it) {
        if (it->second) {
            stop = false;
            unique_ptr<vector<HalfEdgeEdge *>> adj_edge  = mesh->getAdjacentEdge(it->first);
            int size = adj_edge->size();
            for (int i = 0; i < size; ++i) {
                int adj_vert = adj_edge->at(i)->vertex->vertex_id;
                if (mesh_vertices.find(adj_vert) == mesh_vertices.end()) {
                    vertex_boundry[adj_vert] = true;
                    //mesh_vertices.insert(adj_vert);
                }
            }
        }
    }
    if (stop)
        return;
    for (auto it = vertex_boundry.begin(); it != vertex_boundry.end(); ++it) {
        unique_ptr<vector<HalfEdgeEdge *>> adj_edge  = mesh->getAdjacentEdge(it->first);
        int size = adj_edge->size();
        stroke_local_coord[it->first].local_coord.n = vertices[it->first]->normal;
        stroke_local_coord[it->first].local_coord.e1 = Vector3f::Zero();
        stroke_local_coord[it->first].uv = Vector2f::Zero();
        for (int i = 0; i < size; ++i) {
            int adj_vert = adj_edge->at(i)->vertex->vertex_id;
            if (mesh_vertices.find(adj_vert) != mesh_vertices.end()) {
                Vector3f dir = vertices[it->first]->position - vertices[adj_vert]->position;
                float weight = 1.0 / (dir.norm() + epi);
                Vector3f proj = projection(vertices[adj_vert]->normal, dir);
                Vector3f tangent = proj * dir.norm() / proj.norm();
                Vector2f uv = stroke_local_coord[adj_vert].local_coord.uv(tangent);
                stroke_local_coord[it->first].uv += weight * (stroke_local_coord[adj_vert].uv + uv);
                cout<<"uv left="<<stroke_local_coord[adj_vert].uv <<endl;
                cout<<"uv right="<<uv<<endl;
//                cout<<"e1="<<stroke_local_coord[adj_vert].local_coord.e1<<endl;
//                cout<<"e2="<<stroke_local_coord[adj_vert].local_coord.e2<<endl;
//                cout<<"n="<<stroke_local_coord[adj_vert].local_coord.n<<endl;
//                cout<<"local uv="<<stroke_local_coord[adj_vert].uv<<endl;
                NormalCoord tmp_coord = NormalCoord::rotationToNormal(
                            stroke_local_coord[adj_vert].local_coord, vertices[it->first]->normal);
                stroke_local_coord[it->first].local_coord.e1 += weight * tmp_coord.e1;
//                cout<<"weight="<<weight<<endl;
//                cout<<"tmp e1="<<tmp_coord.e1<<endl;
            }
        }
        cout<<"weighted e1="<<stroke_local_coord[it->first].local_coord.e1<<endl;
        cout<<"weighted uv="<<stroke_local_coord[it->first].uv<<endl;
        if (!uvValid(stroke_local_coord[it->first].uv))
            boundry_vertex[it->first] = false;
        stroke_local_coord[it->first].local_coord.e1.normalize();
        stroke_local_coord[it->first].local_coord.e2 = vertices[it->first]->normal.cross(
                    stroke_local_coord[it->first].local_coord.e1);

    }
    for (auto it = vertex_boundry.begin(); it != vertex_boundry.end(); ++it) {
        if (it->second)
            mesh_vertices.insert(it->first);
    }
    updateParameterization(vertex_boundry);
}

void ShadingStroke::strokeParameterize() {
    if (mesh) {
        // {e1, e2, n} as a basis of surface
        vector<Vector3f> e1(mesh_points.size(), -scene->getCamera().u);
        vector<Vector3f> normal(mesh_points.size());
        vector<Vector3f> e2(mesh_points.size());
        unordered_map<int, int> min_dist_vert;
        vector<LocalCoord> curve_coord(mesh_points.size());
        int points_size = mesh_points.size();
        unordered_map<int, HalfEdgeFace *> &faces = mesh->getFaces();
        unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
        for (int i = 0; i < points_size; ++i) {
            if (i == 0 && i + 1 < points_size) {
                e1[i] = (mesh_points[i+1] - mesh_points[i]).normalized();
            } else if (i > 0 && i + 1 < points_size) {
                e1[i] = ((mesh_points[i+1] - mesh_points[i-1]) / 2.0).normalized();
            } else if (i == points_size - 1 && i - 1 >= 0) {
                e1[i] = (mesh_points[i] - mesh_points[i-1]).normalized();
            }
            curve_coord[i].v = 0.0;
            if (i == 0) {
                curve_coord[i].u = 0.0;
            } else if (i > 0) {
                curve_coord[i].u = curve_coord[i - 1].u + (mesh_points[i] - mesh_points[i-1]).norm();
            }
            normal[i] = faces[stroke_face_index[i]]->normal;
            e2[i] = normal[i].cross(e1[i]);
//            cout<<"e1="<<e1[i]<<endl;
//            cout<<"e2="<<e2[i]<<endl;
//            cout<<"n="<<normal[i]<<endl;
            vector<int> &vert_ids = mesh->getFaceVertices(stroke_face_index[i]);
            for(auto &v: vert_ids) {
                mesh_vertices.insert(v);
            }
        }
        // <vertex_id, can_be_extended> key-value
        u_range(0) = -radius;
        u_range(1) = curve_coord[points_size - 1].u + radius;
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
            NormalCoord coord;
            coord.n = normal[nearest_point];
            coord.e1 = e1[nearest_point];
            coord.e2 = e2[nearest_point];

            stroke_local_coord[*it].uv = coord.uv(dist_vec);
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
        GLsizei width = texture.img.cols;
        GLsizei height = texture.img.rows;
        cout<<"width="<<u_range<<",v_length="<<v_range<<endl;
        for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
            if (uvValid(stroke_local_coord[*it].uv)) {
                float u = (stroke_local_coord[*it].uv.x() - u_range(0)) / u_length;
                float v = (stroke_local_coord[*it].uv.y() - v_range(0)) / v_length;
                cout<<"u="<<u<<",v="<<v<<endl;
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

void ShadingStroke::strokeDisplay() {
    if (sample_points.size() > 1) {
        //strokePointDisplay();
        strokeFaceDisplay();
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

ShadingStroke::~ShadingStroke() {
    Stroke::~Stroke();
}

}

