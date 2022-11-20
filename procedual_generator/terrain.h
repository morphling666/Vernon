#ifndef TERRAIN_H
#define TERRAIN_H

#include "erosion.h"
#include "utils/perlin.h"
#include "utils/noise.h"
#include "geometry/voronoi/voronoi.h"

namespace Vernon {

class Terrain {
public:
    Terrain(int width_, int height_, int depth_);
    void addToScene(Scene *sc);
    //fractal method
    void diamondSquareMethod(size_t sz, std::vector<float> &heights);
    void diamondPhase(std::vector<std::vector<float>> &height_map, int iter);
    void squarePhase(std::vector<std::vector<float>> &height_map, int iter);
    //random method
    void perlinNoiseMathod(size_t sz);
    //agent-based method
    void generate();
    bool isInRange(Eigen::Vector3f &pos);
    void render();
protected:
    int width;
    int height;
    int depth;
    std::unique_ptr<Voronoi> voro;
    std::shared_ptr<PolygonMesh> terrain;
    std::vector<GLfloat> render_buffer;
    std::vector<int> ridge_edges;
    std::vector<int> river_edges;
    std::unique_ptr<Graph> ridge_graph;
    std::unique_ptr<Graph> river_graph;

    std::vector<float> height_map;
    std::vector<Eigen::Vector3f> nodes_position;

    std::vector<Eigen::Vector2f> samples;
    std::vector<int> sample_index;

    std::vector<EdgePair> constrained_edges;
    Shader river_shader;
    Shader ridge_shader;
    TextureEntry texture;
    Scene *scene;
};

}

#endif
