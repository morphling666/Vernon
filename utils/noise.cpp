#include "noise.h"

namespace Vernon {
// Author @patriciogv - 2015
// http://patriciogonzalezvivo.com

float fract(float v) {
    return v - std::floor(v);
}

Eigen::Vector2f fract(const Eigen::Vector2f &v) {
    return Eigen::Vector2f(v.x() - std::floor(v.x()),
                           v.y() - std::floor(v.y()));
}

float random (const Eigen::Vector2f &xy) {
    return fract(std::sin(xy.dot(Eigen::Vector2f(12.9898,78.233))) * 43758.5453123);
}

float mix(float a, float b, float alpha) {
    return a * (1.0 - alpha) + b * alpha;
}

Eigen::Vector2f vectorMult(const Eigen::Vector2f &a, const Eigen::Vector2f &b) {
    return Eigen::Vector2f(a.x() * b.x(), a.y() * b.y());
}
// Based on Morgan McGuire @morgan3d
// https://www.shadertoy.com/view/4dS3Wd
float noise(const Eigen::Vector2f &xy) {
    Eigen::Vector2f i(std::floor(xy.x()), std::floor(xy.y()));
    Eigen::Vector2f f = fract(xy);

    // Four corners in 2D of a tile
    float a = random(i);
    float b = random(i + Eigen::Vector2f(1.0, 0.0));
    float c = random(i + Eigen::Vector2f(0.0, 1.0));
    float d = random(i + Eigen::Vector2f(1.0, 1.0));
    Eigen::Vector2f const_val(3.0, 3.0);
    Eigen::Vector2f u = vectorMult(vectorMult(f, f), (const_val - 2.0 * f));

    return mix(a, b, u.x()) +
            (c - a)* u.y() * (1.0 - u.x()) +
            (d - b) * u.x() * u.y();
}


float fractalNoise(const Eigen::Vector2f &xy, int octave, float amplitude, float lacunarity, float gain) {
    float value = 0.0;
    Eigen::Vector2f point = xy;
    for (int i = 0; i < octave; i++) {
        value += amplitude * noise(point);
        point *= lacunarity;
        amplitude *= gain;
    }
    return value;
}


}
