#include "erosion.h"

namespace Vernon {

Erosion::Erosion(std::shared_ptr<Geometry::PolygonMesh> &m, std::vector<float> &h, std::vector<Eigen::Vector3f> &pos,
                 std::vector<float> &lift, int sim_step)
    : step(sim_step) {
    mesh = m;
    int size = h.size();
    nodes_position.resize(size);
    water_volume.resize(size, 5.0);
    sediment.resize(size, 1.0);
    uplift = lift;
    for (int i = 0; i < size; ++i) {
        nodes_position[i].x() = pos[i].x();
        nodes_position[i].y() = pos[i].y();
        nodes_position[i].z() = h[i];
    }
}

void Erosion::run() {
    srand((unsigned)time(NULL));
    int node_size = nodes_position.size();
    for (int i = 0; i < step; ++i) {
        ErosionType type = static_cast<ErosionType>(rand() % 2);
        int node_index = rand() % node_size;
        switch (type) {
        case THERMAL_EROSION:
            thermalErosion(node_index);
            break;
        case HYDRAULIC_EROSION:
            hydraulicErosion(node_index);
            break;
        default:
            break;
        }
    }
    std::unordered_map<int, Geometry::HalfEdgeVertex *> &vertex = mesh->getVertices();
    for (auto it = vertex.begin(); it != vertex.end(); ++it) {
        // it->second->position = nodes_position[it->first];
        it->second->position.x() = nodes_position[it->first].x();
        it->second->position.y() = nodes_position[it->first].z();
        it->second->position.z() = -nodes_position[it->first].y();
    }
    mesh->meshUpdate();
}

void Erosion::thermalErosion(int node_index) {
    float talus_angle = 10.0;
    std::unique_ptr<std::vector<Geometry::HalfEdgeEdge *>> adj_edges = mesh->getAdjacentEdge(node_index);
    int adj_edge_size = adj_edges->size();
    float ct = 0.1;
    for (int i = 0; i < adj_edge_size; ++i) {
        int vert_idx = adj_edges->at(i)->vertex->vertex_id;
        float delta = (nodes_position[node_index] - nodes_position[vert_idx]).z();
        if (delta > talus_angle) {
            /*float after_erosion = nodes_position[vert_idx].z() + ct * (delta - talus_angle);
            float delta_h = after_erosion - nodes_position[vert_idx].z();
            nodes_position[vert_idx].z() = after_erosion + delta_h * uplift[vert_idx];*/
            nodes_position[vert_idx].z() = nodes_position[vert_idx].z() + ct * (delta - talus_angle);
        }
    }
}

void Erosion::hydraulicErosion(int node_index) {
    float Kd = 0.1;
    float Kc = 5.0;
    float Ks = 0.3;
    std::unique_ptr<std::vector<Geometry::HalfEdgeEdge *>> adj_edges = mesh->getAdjacentEdge(node_index);
    int adj_edge_size = adj_edges->size();
    if (!adj_edge_size)
        return;
    std::vector<int> candidate_vert;
    Eigen::Vector2f cur_pos(nodes_position[node_index].x(), nodes_position[node_index].y());
    for (int i = 0; i < adj_edge_size; ++i) {
        int vert_idx = adj_edges->at(i)->vertex->vertex_id;
        Eigen::Vector2f adj_pos(nodes_position[vert_idx].x(), nodes_position[vert_idx].y());
        float slop = (nodes_position[node_index].z() - nodes_position[vert_idx].z()) / (cur_pos - adj_pos).norm();
        if (slop > 0.0)
            candidate_vert.emplace_back(vert_idx);
    }
    int candidate_size = candidate_vert.size();
    if (!candidate_size)
        return;
    int vert_idx = candidate_vert[rand() % candidate_size];
    float delta_water = std::min(water_volume[node_index], nodes_position[node_index].z() + water_volume[node_index] -
                                                               nodes_position[vert_idx].z() - water_volume[vert_idx]);
    if (delta_water <= 0.0) {
        /*float after_erosion = nodes_position[node_index].z() + Kd * sediment[node_index];
        float delta_h = after_erosion - nodes_position[node_index].z();
        nodes_position[node_index].z() = after_erosion + delta_h * uplift[node_index];*/
        nodes_position[node_index].z() = nodes_position[node_index].z() + Kd * sediment[node_index];
        sediment[node_index] = (1.0 - Kd) * sediment[node_index];
    } else {
        water_volume[node_index] -= delta_water;
        water_volume[vert_idx] += delta_water;
        float capacity = Kc * delta_water;
        if (sediment[node_index] >= capacity) {
            sediment[vert_idx] += capacity;
            /*float after_erosion = Kd * (sediment[node_index] - capacity);
            float delta_h = after_erosion - nodes_position[node_index].z();
            nodes_position[node_index].z() = after_erosion + delta_h * uplift[node_index];*/
            nodes_position[node_index].z() += Kd * (sediment[node_index] - capacity);
            sediment[node_index] = (1.0 - Kd) * (sediment[node_index] - capacity);
        } else {
            sediment[vert_idx] = sediment[vert_idx] + sediment[node_index] + Ks * (capacity - sediment[node_index]);
            /*float after_erosion = nodes_position[node_index].z() - Ks * (capacity - sediment[node_index]);
            float delta_h = after_erosion - nodes_position[node_index].z();
            nodes_position[node_index].z() = after_erosion + delta_h * uplift[node_index];*/
            nodes_position[node_index].z() = nodes_position[node_index].z() - Ks * (capacity - sediment[node_index]);
            sediment[node_index] = 0.0;
        }
    }
}

} // namespace Vernon
