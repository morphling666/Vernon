#ifndef TERRAIN_H
#define TERRAIN_H

#include "basic_shape/plane.h"
#include "utils/perlin.h"

class Terrain {
public:
    std::unique_ptr<Plane> diamondSquareMethod(size_t sz, std::vector<float> &heights);
    void diamondPhase(std::vector<std::vector<float>> &height_map, int iter);
    void squarePhase(std::vector<std::vector<float>> &height_map, int iter);
    Plane *perlinNoiseMathod(size_t sz);
};

#endif
