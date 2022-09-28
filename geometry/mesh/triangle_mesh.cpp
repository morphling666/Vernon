#include "triangle_mesh.h"
using namespace std;
using namespace Eigen;

namespace Vernon {


TriangleMesh::TriangleMesh()
{

}

void TriangleMesh::loopSubdivision() {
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
    TriangleMesh subdivision_mesh;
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

void TriangleMesh::subdivision(SubdivisionType type, int level) {
    for (int i = 0; i < level; ++i) {
        switch (type) {
        case LOOP_SUBDIVISION:
            loopSubdivision();
            break;
        case CATNULLCLARK_SUBDIVISION:
            CatmullClarkSubdivision();
        default:
            break;
        }
    }
}

TriangleMesh::~TriangleMesh() {
    reset();
}

}
