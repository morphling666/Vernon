#ifndef TERRAIN_H
#define TERRAIN_H

#include "erosion.h"
#include "geometry/voronoi/voronoi.h"
#include "render/shader/shader.h"
#include "scene/object.h"
#include "utils/noise.h"
#include "utils/perlin.h"

namespace vernon {

class Terrain : public Object {
public:
    Terrain(int width_, int height_, int depth_);
    // fractal method
    void diamondSquareMethod(size_t sz, std::vector<float> &heights);
    void diamondPhase(std::vector<std::vector<float>> &height_map, int iter);
    void squarePhase(std::vector<std::vector<float>> &height_map, int iter);
    // random method
    void perlinNoiseMathod(size_t sz);
    // agent-based method
    void generate();
    bool isInRange(Eigen::Vector3f &pos);
    void render();

protected:
    int width;
    int height;
    int depth;
    std::unique_ptr<geometry::Voronoi> voro;
    geometry::PolygonMesh *terrain;
    std::vector<float> render_buffer;
    std::vector<int> ridge_edges;
    std::vector<int> river_edges;
    std::unique_ptr<Graph> ridge_graph;
    std::unique_ptr<Graph> river_graph;

    std::vector<float> height_map;
    std::vector<Eigen::Vector3f> nodes_position;

    std::vector<Eigen::Vector2f> samples;
    std::vector<int> sample_index;

    std::vector<geometry::EdgePair> constrained_edges;
    render::Shader river_shader;
    render::Shader ridge_shader;
};

} // namespace vernon

#endif
