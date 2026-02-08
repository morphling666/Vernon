#include "noise.h"

namespace vernon {
// Author @patriciogv - 2015
// http://patriciogonzalezvivo.com

f32 fract(f32 v) { return v - std::floor(v); }

Eigen::Vector2f fract(const Eigen::Vector2f &v) {
    return Eigen::Vector2f(v.x() - std::floor(v.x()), v.y() - std::floor(v.y()));
}

f32 random(const Eigen::Vector2f &xy) {
    return fract(std::sin(xy.dot(Eigen::Vector2f(12.9898, 78.233))) * 43758.5453123);
}

f32 mix(f32 a, f32 b, f32 alpha) { return a * (1.0 - alpha) + b * alpha; }

Eigen::Vector2f vectorMult(const Eigen::Vector2f &a, const Eigen::Vector2f &b) {
    return Eigen::Vector2f(a.x() * b.x(), a.y() * b.y());
}
// Based on Morgan McGuire @morgan3d
// https://www.shadertoy.com/view/4dS3Wd
f32 noise(const Eigen::Vector2f &xy) {
    Eigen::Vector2f i(std::floor(xy.x()), std::floor(xy.y()));
    Eigen::Vector2f f = fract(xy);

    // Four corners in 2D of a tile
    f32 a = random(i);
    f32 b = random(i + Eigen::Vector2f(1.0, 0.0));
    f32 c = random(i + Eigen::Vector2f(0.0, 1.0));
    f32 d = random(i + Eigen::Vector2f(1.0, 1.0));
    Eigen::Vector2f const_val(3.0, 3.0);
    Eigen::Vector2f u = (f.cwiseProduct(f)).cwiseProduct(const_val - 2.0 * f);

    return mix(a, b, u.x()) + (c - a) * u.y() * (1.0 - u.x()) + (d - b) * u.x() * u.y();
}

f32 fractalNoiseOld(const Eigen::Vector2f &xy, i32 octave, f32 amplitude, f32 lacunarity, f32 gain) {
    f32 value = 0.0;
    f32 frequency = 1.0;
    for (i32 i = 0; i < octave; i++) {
        value += amplitude * noise(xy * frequency);
        frequency *= lacunarity;
        amplitude *= gain;
    }
    return value;
}

} // namespace vernon
