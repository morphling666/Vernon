#include "asset/asset_service.h"
#include "render/asset/texture/texture_asset_provider.h"
#include "scene/scene.h"
#include "utils/format.hpp"
#include "utils/sample_algorithm.h"

using namespace vernon::geometry;

namespace vernon {

Terrain::Terrain(int width_, int height_, int depth_) : Object(), terrain(nullptr) {
    width = width_;
    height = height_;
    depth = depth_;
    voro = std::make_unique<geometry::Voronoi>();

    river_shader.shaderInit(vernon_base_dir + "Vernon/shaders/terrain/river.vert",
                            vernon_base_dir + "Vernon/shaders/terrain/river.frag");
    ridge_shader.shaderInit(vernon_base_dir + "Vernon/shaders/terrain/ridge.vert",
                            vernon_base_dir + "Vernon/shaders/terrain/ridge.frag");
}

void Terrain::diamondSquareMethod(size_t sz, std::vector<float> &heights) {
    size_t width = (1 << static_cast<size_t>(ceil(log2(sz))));

    // terrain = addGeometry<geometry::Plane>();
    std::vector<std::vector<float>> height_map(width + 1, std::vector<float>(width + 1, 0.0f));
    height_map[0][0] = heights[0];
    height_map[0][width] = heights[1];
    height_map[width][0] = heights[2];
    height_map[width][width] = heights[3];
    int iters = width >> 1;
    for (int i = 0; i < iters; ++i) {
        diamondPhase(height_map, i);
        squarePhase(height_map, i);
    }
}

void Terrain::diamondPhase(std::vector<std::vector<float>> &height_map, int iter) {
    size_t sz = height_map.size();
    size_t square = (1 << (iter << 1));
    int grid_sz = sqrt(square);
}

void Terrain::squarePhase(std::vector<std::vector<float>> &height_map, int iter) { size_t sz = height_map.size(); }

void Terrain::perlinNoiseMathod(size_t sz) {
    size_t width = (1 << static_cast<size_t>(ceil(log2(sz))));
    std::vector<std::vector<float>> height_map(width + 1, std::vector<float>(width + 1, 0.0f));
    utils::Perlin noise;
    double x_offset = 0.0;
    for (size_t i = 0; i < width + 1; ++i) {
        double y_offset = 0.0;
        for (size_t j = 0; j < width + 1; ++j) {
            height_map[i][j] = noise.perlin(x_offset, y_offset, 0.0);
            height_map[i][j] = 20 * height_map[i][j] - 40;
            y_offset += 0.1;
        }
        x_offset += 0.1;
    }
    // terrain = addGeometry<geometry::Plane>(width, width, width, width, height_map);
}

bool Terrain::isInRange(Eigen::Vector3f &pos) {
    if (pos.x() < -width || pos.x() > width)
        return false;
    if (pos.y() < -height || pos.y() > height)
        return false;
    return true;
}

void Terrain::render() {
    std::shared_ptr<Camera> camera; // = scene->getActiveCamera();
    const Eigen::Matrix4f &projection = camera->projection();
    Eigen::Matrix4f model(Eigen::Matrix4f::Identity());
    const Eigen::Matrix4f &view = camera->view();
    GLuint VAO, VBO, EBO;
    //    // render river
    //    river_shader.shaderBind();

    //    river_shader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
    //                                    "projection");
    //    river_shader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
    //                                    "model");
    //    river_shader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    //    glGenVertexArrays(1, &VAO);
    //    glGenBuffers(1, &VBO);
    //    glBindVertexArray(VAO);
    //    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    //    glBufferData(GL_ARRAY_BUFFER, render_buffer.size() * sizeof(GLfloat),
    //                 render_buffer.data(), GL_STATIC_DRAW);
    //    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
    //                          (void *)0);
    //    glEnableVertexAttribArray(0);

    //    glGenBuffers(1, &EBO);
    //    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    //    glBufferData(GL_ELEMENT_ARRAY_BUFFER, river_edges.size() * sizeof(int),
    //                 river_edges.data(), GL_STATIC_DRAW);
    //    glDrawElements(GL_LINES, river_edges.size(), GL_UNSIGNED_INT, 0);

    //    glDeleteVertexArrays(1, &VAO);
    //    glDeleteBuffers(1, &VBO);
    //    glDeleteBuffers(1, &EBO);

    //    river_shader.shaderRelease();
    //    //render ridge
    //    ridge_shader.shaderBind();
    //    ridge_shader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
    //                                    "projection");
    //    ridge_shader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
    //                                    "model");
    //    ridge_shader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    //    glGenVertexArrays(1, &VAO);
    //    glGenBuffers(1, &VBO);
    //    glBindVertexArray(VAO);
    //    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    //    glBufferData(GL_ARRAY_BUFFER, render_buffer.size() * sizeof(GLfloat),
    //                 render_buffer.data(), GL_STATIC_DRAW);
    //    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
    //                          (void *)0);
    //    glEnableVertexAttribArray(0);

    //    glGenBuffers(1, &EBO);
    //    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);

    //    glBufferData(GL_ELEMENT_ARRAY_BUFFER, ridge_edges.size() * sizeof(int),
    //                 ridge_edges.data(), GL_STATIC_DRAW);
    //    glDrawElements(GL_LINES, ridge_edges.size(), GL_UNSIGNED_INT, 0);

    //    glDeleteVertexArrays(1, &VAO);
    //    glDeleteBuffers(1, &VBO);
    //    glDeleteBuffers(1, &EBO);

    //    ridge_shader.shaderRelease();
}

void Terrain::generate() {
    int number = 20;
    float lambda = 10.0f;
    srand((unsigned)time(NULL));
    for (int i = 0; i < number; ++i) {
        float x = static_cast<float>(rand() % (2 * width) - width);
        float y = static_cast<float>(rand() % (2 * height) - height);
        float z = static_cast<float>(rand() % depth);
        height_map.emplace_back(z);
        nodes_position.emplace_back(Eigen::Vector3f(x, y, 0.0));
    }
    voro->genDVPair(nodes_position);
    std::unique_ptr<Graph> graph = voro->getDelaunay()->mapToGraph();
    int rou = 1;
    std::unordered_map<DirectedEdge, geometry::HalfEdgeEdge *> &edge_map = voro->getDelaunay()->getHalfEdges();
    for (auto it = edge_map.begin(); it != edge_map.end(); ++it) {
        int u = it->first.u;
        int v = it->first.v;
        float cost =
            (nodes_position[u] - nodes_position[v]).norm() / std::pow(std::min(height_map[u], height_map[v]), rou);
        graph->updateCost(u, v, cost);
    }

    int node_idx = graph->adjacent_table.begin()->first;
    ridge_graph = graph->MST(node_idx);

    std::unordered_set<UndirectedEdge> edge_pair;
    std::unordered_set<UndirectedEdge> new_edge;
    for (auto it = ridge_graph->adjacent_table.begin(); it != ridge_graph->adjacent_table.end(); ++it) {
        int u = it->first;
        for (auto iter = ridge_graph->adjacent_table[u].begin(); iter != ridge_graph->adjacent_table[u].end(); ++iter) {
            int v = iter->first;
            UndirectedEdge e(u, v);
            if (edge_pair.find(e) == edge_pair.end()) {
                float t = (static_cast<float>(rand()) / static_cast<float>(RAND_MAX)) * 0.4 + 0.3;
                float t_z = (static_cast<float>(rand()) / static_cast<float>(RAND_MAX)) * 0.4 + 0.1;
                edge_pair.insert(e);
                Eigen::Vector3f saddle = (1.0 - t) * nodes_position[u] + t * nodes_position[v];
                float height = t_z * std::min(height_map[u], height_map[v]);
                int new_node_index = nodes_position.size();

                new_edge.insert(UndirectedEdge(u, new_node_index));
                new_edge.insert(UndirectedEdge(new_node_index, v));
                nodes_position.emplace_back(saddle);
                height_map.emplace_back(height);
            }
        }
    }
    for (auto it = new_edge.begin(); it != new_edge.end(); ++it) {
        ridge_graph->addEdge(EdgeNode(it->u, it->v));
        ridge_graph->addEdge(EdgeNode(it->v, it->u));
    }
    for (auto it = edge_pair.begin(); it != edge_pair.end(); ++it) {
        ridge_graph->deleteEdge(it->u, it->v);
        ridge_graph->deleteEdge(it->v, it->u);
    }

    voro->genDVPair(nodes_position);

    river_graph = voro->getVoronoi()->mapToGraph();
    std::unordered_set<UndirectedEdge> river_edge_pair;
    for (auto it = river_graph->adjacent_table.begin(); it != river_graph->adjacent_table.end(); ++it) {
        int u = it->first;
        for (auto iter = it->second.begin(); iter != it->second.end(); ++iter) {
            int v = iter->first;
            UndirectedEdge e(u, v);
            if (river_edge_pair.find(e) == river_edge_pair.end()) {
                river_edge_pair.insert(e);
            }
        }
    }
    edge_pair.clear();
    for (auto it = ridge_graph->adjacent_table.begin(); it != ridge_graph->adjacent_table.end(); ++it) {
        int u = it->first;
        for (auto iter = it->second.begin(); iter != it->second.end(); ++iter) {
            int v = iter->first;
            UndirectedEdge e(u, v);
            if (edge_pair.find(e) == edge_pair.end()) {
                edge_pair.insert(e);
                double x1 = voro->getDelaunay()->getVertices()[u]->position.x();
                double y1 = voro->getDelaunay()->getVertices()[u]->position.y();
                double x2 = voro->getDelaunay()->getVertices()[v]->position.x();
                double y2 = voro->getDelaunay()->getVertices()[v]->position.y();
                for (auto river_node_it = river_edge_pair.begin(); river_node_it != river_edge_pair.end();
                     ++river_node_it) {
                    double x3 = voro->getVoronoi()->getVertices()[river_node_it->u]->position.x();
                    double y3 = voro->getVoronoi()->getVertices()[river_node_it->u]->position.y();
                    double x4 = voro->getVoronoi()->getVertices()[river_node_it->v]->position.x();
                    double y4 = voro->getVoronoi()->getVertices()[river_node_it->v]->position.y();
                    double x, y;
                    if (utils::lineSegmentIntersect2D(x1, y1, x2, y2, x3, y3, x4, y4, &x, &y)) {
                        river_graph->deleteEdge(river_node_it->u, river_node_it->v);
                        river_graph->deleteEdge(river_node_it->v, river_node_it->u);
                    }
                }
            }
        }
    }

    std::vector<int> outliers;
    std::unordered_map<int, int> river_node_map;
    int max_river_idx = 0;
    float kappa = 1.0;
    for (auto it = river_graph->adjacent_table.begin(); it != river_graph->adjacent_table.end(); ++it) {
        int voro_vertex = it->first;
        max_river_idx = voro_vertex > max_river_idx ? voro_vertex : max_river_idx;
        if (!isInRange(voro->getVoronoi()->getVertices()[voro_vertex]->position)) {
            outliers.emplace_back(voro_vertex);
            continue;
        }
        std::vector<int> &vert = voro->getDelaunay()->getFaceVertices(voro_vertex);
        int id1 = vert[0];
        int id2 = vert[1];
        int id3 = vert[2];
        float v1 = height_map[id1];
        float v2 = height_map[id2];
        float v3 = height_map[id3];
        float dist = (voro->getVoronoi()->getVertices()[voro_vertex]->position -
                      voro->getDelaunay()->getVertices()[id1]->position)
                         .norm();
        float height = std::min(std::min(v1, v2), v3) - kappa * dist;
        // height = 0.0;
        river_node_map[voro_vertex] = nodes_position.size();
        nodes_position.emplace_back(voro->getVoronoi()->getVertices()[voro_vertex]->position);
        height_map.emplace_back(height);
    }
    for (auto &v : outliers)
        river_graph->deleteVertex(v);

    voro->genDVPair(nodes_position);

    // make sure ridge node satisfy mesh distance lambda
    std::unordered_set<UndirectedEdge> constrained_edges;
    edge_pair.clear();
    new_edge.clear();
    for (auto it = ridge_graph->adjacent_table.begin(); it != ridge_graph->adjacent_table.end(); ++it) {
        int u = it->first;
        for (auto iter = it->second.begin(); iter != it->second.end(); ++iter) {
            int v = iter->first;
            UndirectedEdge e(u, v);
            if (edge_pair.find(e) == edge_pair.end()) {
                edge_pair.insert(e);
                float dist = (nodes_position[u] - nodes_position[v]).norm();
                Eigen::Vector3f dir = (nodes_position[v] - nodes_position[u]).normalized();
                int inner_node_size = std::floor(dist / lambda);
                int prev_idx = u;
                for (int i = 0; i < inner_node_size; ++i) {
                    float scalar = (float)(i + 1) / (float)(inner_node_size + 1);
                    Eigen::Vector3f inner_pos = (1.0 - scalar) * nodes_position[u] + scalar * nodes_position[v];
                    Eigen::Vector3f orth_dir(dir.y(), -dir.x(), 0.0);
                    float disturb = 2.0 * static_cast<float>(rand()) / static_cast<float>(RAND_MAX) - 1.0;
                    inner_pos += disturb * orth_dir * lambda;
                    float height = (1.0 - scalar) * height_map[u] + scalar * height_map[v];
                    constrained_edges.insert(UndirectedEdge(prev_idx, nodes_position.size()));
                    new_edge.insert(UndirectedEdge(prev_idx, nodes_position.size()));
                    prev_idx = nodes_position.size();
                    nodes_position.emplace_back(inner_pos);
                    height_map.emplace_back(height);
                }
                constrained_edges.insert(UndirectedEdge(prev_idx, v));
                new_edge.insert(UndirectedEdge(prev_idx, v));
            }
        }
    }
    for (auto it = new_edge.begin(); it != new_edge.end(); ++it) {
        ridge_graph->addEdge(EdgeNode(it->u, it->v));
        ridge_graph->addEdge(EdgeNode(it->v, it->u));
    }
    for (auto it = edge_pair.begin(); it != edge_pair.end(); ++it) {
        ridge_graph->deleteEdge(it->u, it->v);
        ridge_graph->deleteEdge(it->v, it->u);
    }
    // make sure river node satisfy mesh distance lambda
    edge_pair.clear();
    new_edge.clear();
    for (auto it = river_graph->adjacent_table.begin(); it != river_graph->adjacent_table.end(); ++it) {
        int river_u = it->first;
        int u = river_node_map[river_u];
        for (auto iter = it->second.begin(); iter != it->second.end(); ++iter) {
            int river_v = iter->first;
            int v = river_node_map[river_v];
            UndirectedEdge e(river_v, river_u);
            if (edge_pair.find(e) == edge_pair.end()) {
                edge_pair.insert(e);
                float dist = (nodes_position[u] - nodes_position[v]).norm();
                Eigen::Vector3f dir = (nodes_position[v] - nodes_position[u]).normalized();
                int inner_node_size = std::floor(dist / lambda);
                int prev_idx = u;
                int prev_river_idx = river_u;
                for (int i = 0; i < inner_node_size; ++i) {
                    float scalar = (float)(i + 1) / (float)(inner_node_size + 1);
                    Eigen::Vector3f inner_pos = (1.0 - scalar) * nodes_position[u] + scalar * nodes_position[v];
                    Eigen::Vector3f orth_dir(dir.y(), -dir.x(), 0.0);
                    float disturb = 2.0 * static_cast<float>(rand()) / static_cast<float>(RAND_MAX) - 1.0;
                    inner_pos += disturb * orth_dir * lambda / 5.0;
                    float height = (1.0 - scalar) * height_map[u] + scalar * height_map[v];
                    constrained_edges.insert(UndirectedEdge(prev_idx, nodes_position.size()));
                    int new_node = ++max_river_idx;
                    new_edge.insert(UndirectedEdge(prev_river_idx, new_node));
                    river_node_map[new_node] = nodes_position.size();
                    prev_idx = nodes_position.size();
                    prev_river_idx = new_node;
                    nodes_position.emplace_back(inner_pos);
                    height_map.emplace_back(height);
                }
                constrained_edges.insert(UndirectedEdge(prev_idx, v));
                new_edge.insert(UndirectedEdge(prev_river_idx, river_v));
            }
        }
    }
    for (auto it = new_edge.begin(); it != new_edge.end(); ++it) {
        river_graph->addEdge(EdgeNode(it->u, it->v));
        river_graph->addEdge(EdgeNode(it->v, it->u));
    }
    for (auto it = edge_pair.begin(); it != edge_pair.end(); ++it) {
        river_graph->deleteEdge(it->u, it->v);
        river_graph->deleteEdge(it->v, it->u);
    }
    // subdivision whole plane to satisfy mesh distance lambda
    samples = utils::SampleAlgorithm::PoissonDiskSampling2D(Eigen::Vector2f(-width, width),
                                                            Eigen::Vector2f(-height, height), lambda);
    int sample_size = samples.size();
    for (int i = 0; i < sample_size; ++i) {
        int nearest_river_node = 0;
        float river_min_dist = std::numeric_limits<float>::max();
        Eigen::Vector3f tmp(samples[i].x(), samples[i].y(), 0.0);
        for (auto it = river_graph->adjacent_table.begin(); it != river_graph->adjacent_table.end(); ++it) {
            int node = it->first;
            Eigen::Vector3f river_node(nodes_position[river_node_map[node]].x(),
                                       nodes_position[river_node_map[node]].y(), 0.0);
            float dist = (river_node - tmp).norm();
            if (dist < river_min_dist) {
                nearest_river_node = node;
                river_min_dist = dist;
            }
        }
        float ridge_min_dist = std::numeric_limits<float>::max();
        int nearest_ridge_node = 0;
        for (auto it = ridge_graph->adjacent_table.begin(); it != ridge_graph->adjacent_table.end(); ++it) {
            int node = it->first;
            Eigen::Vector3f ridge_node(nodes_position[node].x(), nodes_position[node].y(), 0.0);
            float dist = (ridge_node - tmp).norm();
            if (dist < ridge_min_dist) {
                nearest_ridge_node = node;
                ridge_min_dist = dist;
            }
        }
        float river_width = 20.0;
        float ridge_width = 10.0;
        float height = 0;
        if (river_min_dist < river_width)
            height = height_map[river_node_map[nearest_river_node]];
        else if (ridge_min_dist < ridge_width)
            height = height_map[nearest_ridge_node];
        else {
            float alpha = ridge_min_dist / (ridge_min_dist + river_min_dist - river_width);
            height =
                (1.0 - alpha) * height_map[nearest_ridge_node] + alpha * height_map[river_node_map[nearest_river_node]];
        }
        nodes_position.emplace_back(tmp);
        height_map.emplace_back(height);
    }

    voro->genDVPair(nodes_position);
    voro->applyConstrainEdges(constrained_edges);

    std::unordered_map<int, geometry::HalfEdgeVertex *> &vertex = voro->getDelaunay()->getVertices();
    for (auto it = vertex.begin(); it != vertex.end(); ++it) {
        it->second->tex.x() = (it->second->position.x() + width) / (2.0 * width);
        it->second->tex.y() = (it->second->position.y() + height) / (2.0 * height);
        float noise =
            fractalNoiseOld(Eigen::Vector2f(it->second->position.x(), it->second->position.y()), 4, 0.5, 5.0, 0.5);
        height_map[it->first] += noise;
        it->second->position.z() = height_map[it->first];
    }
    // voro->getDelaunay()->meshUpdate();
    int point_size = height_map.size();
    float radius = 200;
    std::vector<float> uplifted(point_size);
    for (int i = 0; i < point_size; ++i) {
        Eigen::Vector3f tmp(nodes_position[i].x(), nodes_position[i].y(), 0.0);
        float ridge_min_dist = std::numeric_limits<float>::max();
        int nearest_ridge_node = 0;
        for (auto it = ridge_graph->adjacent_table.begin(); it != ridge_graph->adjacent_table.end(); ++it) {
            int node = it->first;
            Eigen::Vector3f ridge_node(nodes_position[node].x(), nodes_position[node].y(), 0.0);
            float dist = (ridge_node - tmp).norm();
            if (dist < ridge_min_dist) {
                nearest_ridge_node = node;
                ridge_min_dist = dist;
            }
        }
        float r = ridge_min_dist / radius;
        uplifted[i] = std::pow(1.0 - r * r, 3.0);
    }

    Erosion erosion(voro->getDelaunay(), height_map, nodes_position, uplifted, 20000);
    erosion.run();

    std::shared_ptr<render::PBRMaterial> material = std::make_shared<render::PBRMaterial>(0.9, 0.1);
    auto provider = asset::AssetService::provider<render::Texture2DProvider>();
    if (!provider) {
        VERNON_PANIC("Failed to query Texture2DProvider: {}", provider.unwrap_err());
    }
    auto &texture_provider = provider.unwrap().get();
    auto albedo = texture_provider.import(vernon_base_dir + "assets/builtin/models/gltf/cave/siEoZ_2K_Albedo.jpg");
    auto normal = texture_provider.import(vernon_base_dir + "assets/builtin/models/gltf/cave/siEoZ_2K_Normal_LOD0.jpg",
                                          {}, false, render::TextureColorSpace::Linear);
    if (!albedo || !normal) {
        VERNON_PANIC("Failed to import procedural terrain textures");
    }
    material->setAlbedoMap(*std::move(albedo).unwrap());
    material->setNormalMap(*std::move(normal).unwrap());
    // voro->getDelaunay()->applyMaterial(material);
    // terrain = voro->getDelaunay();
    // terrain = addGeometry<geometry::PolygonMesh>(*voro->getDelaunay());
    //    for(auto it = vertex.begin(); it != vertex.end(); ++it) {
    //        int i = it->first;
    //        if (render_buffer.size() / 3 <= i)
    //            render_buffer.resize(3 * (i + 1));
    //        render_buffer[3 * i] = it->second->position.x();
    //        render_buffer[3 * i + 1] = it->second->position.y();
    //        render_buffer[3 * i + 2] = it->second->position.z();
    //    }
    //    edge_pair.clear();
    //    for (auto it = ridge_graph->adjacent_table.begin(); it != ridge_graph->adjacent_table.end(); ++it) {
    //        int u = it->first;
    //        for (auto iter = ridge_graph->adjacent_table[u].begin(); iter != ridge_graph->adjacent_table[u].end();
    //        ++iter) {
    //            int v = iter->first;
    //            EdgePair e(u, v);
    //            if (edge_pair.find(e) == edge_pair.end()) {
    //                edge_pair.insert(e);
    //                ridge_edges.emplace_back(u);
    //                ridge_edges.emplace_back(v);
    //            }
    //        }
    //    }
    //    edge_pair.clear();
    //    for (auto it = river_graph->adjacent_table.begin(); it != river_graph->adjacent_table.end(); ++it) {
    //        int u = it->first;
    //        for (auto iter = river_graph->adjacent_table[u].begin(); iter != river_graph->adjacent_table[u].end();
    //        ++iter) {
    //            int v = iter->first;
    //            EdgePair e(u, v);
    //            if (edge_pair.find(e) == edge_pair.end()) {
    //                edge_pair.insert(e);
    //                river_edges.emplace_back(river_node_map[u]);
    //                river_edges.emplace_back(river_node_map[v]);
    //            }
    //        }
    //    }
}

} // namespace vernon
