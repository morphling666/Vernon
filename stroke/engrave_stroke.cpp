#include "Scene.h"
using namespace Eigen;
using namespace std;

namespace Vernon {

EngraveStroke::EngraveStroke(Scene *sc)
    : ShadingStroke(sc) {

}

void EngraveStroke::strokeSampling(Eigen::Vector2f &pos) {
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
            // mesh->setExternalTexture(texture);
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

void EngraveStroke::strokeTerminate() {
    Stroke::strokeTerminate();
    for (auto it = mesh_vertices.begin(); it != mesh_vertices.end(); ++it) {
        if (uvValid(stroke_local_coord[*it].uv)) {
            float v = radius - stroke_local_coord[*it].uv.y();
            mesh->getVertices()[*it]->position -= v * scene->getCamera().direction;
            //mesh->getVertices()[*it]->position -= v * mesh->getVertices()[*it]->normal;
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

}