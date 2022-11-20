#ifndef NOISE_H
#define NOISE_H

#include "utils.h"

namespace Vernon {

float fractalNoise(const Eigen::Vector2f &xy, int octave, float amplitude, float lacunarity, float gain);

}

#endif
