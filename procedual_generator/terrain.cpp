#include "terrain.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

std::unique_ptr<Plane> Terrain::diamondSquareMethod(size_t sz, vector<float> &heights) {
    size_t width = (1 << static_cast<size_t>(ceil(log2(sz))));
    std::unique_ptr<Plane> terrain(new Plane());
    vector<vector<float>> height_map(width + 1, vector<float>(width + 1, 0.0f));
    height_map[0][0] = heights[0];
    height_map[0][width] = heights[1];
    height_map[width][0] = heights[2];
    height_map[width][width] = heights[3];
    int iters = width >> 1;
    for(int i = 0; i < iters; ++i) {
        diamondPhase(height_map, i);
        squarePhase(height_map, i);
    }
    return terrain;
}

void Terrain::diamondPhase(std::vector<std::vector<float>> &height_map, int iter) {
    size_t sz = height_map.size();
    size_t square = (1 << (iter << 1));
    int grid_sz = sqrt(square);

}

void Terrain::squarePhase(std::vector<std::vector<float>> &height_map, int iter) {
    size_t sz = height_map.size();
}

Plane *Terrain::perlinNoiseMathod(size_t sz) {
    size_t width = (1 << static_cast<size_t>(ceil(log2(sz))));
    vector<vector<float>> height_map(width + 1, vector<float>(width + 1, 0.0f));
    Perlin noise;
    double x_offset = 0.0;
    for(size_t i = 0; i < width + 1; ++i) {
        double y_offset = 0.0;
        for(size_t j = 0; j < width + 1; ++j) {
            height_map[i][j] = noise.perlin(x_offset, y_offset, 0.0);
            height_map[i][j] = 20 * height_map[i][j] - 40;
            y_offset += 0.1;
        }
        x_offset += 0.1;
    }
    Plane *terrain = new Plane(width, width, width, width, height_map);
    return terrain;
}

}
