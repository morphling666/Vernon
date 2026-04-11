#ifndef NOISE_H
#define NOISE_H

#include "types.h"
#include <Eigen/Eigen>
#include <type_traits>

namespace vernon {

/// \brief OpenSimplex-style 3D noise
template <typename T> std::enable_if_t<is_any_same_v<T, f32, f64>, T> OpenSimplex2(const Eigen::Vector<T, 3> &xyz) {
    constexpr T stretch_3d = -1.0 / 6.0;
    constexpr T squish_3d = 1.0 / 3.0;
    constexpr T norm_3d = 103.0;

    // Permutation table (classic)
    static constexpr std::array<i32, 256> perm = {
        151, 160, 137, 91,  90,  15,  131, 13,  201, 95,  96,  53,  194, 233, 7,   225, 140, 36,  103, 30,  69,  142,
        8,   99,  37,  240, 21,  10,  23,  190, 6,   148, 247, 120, 234, 75,  0,   26,  197, 62,  94,  252, 219, 203,
        117, 35,  11,  32,  57,  177, 33,  88,  237, 149, 56,  87,  174, 20,  125, 136, 171, 168, 68,  175, 74,  165,
        71,  134, 139, 48,  27,  166, 77,  146, 158, 231, 83,  111, 229, 122, 60,  211, 133, 230, 220, 105, 92,  41,
        55,  46,  245, 40,  244, 102, 143, 54,  65,  25,  63,  161, 1,   216, 80,  73,  209, 76,  132, 187, 208, 89,
        18,  169, 200, 196, 135, 130, 116, 188, 159, 86,  164, 100, 109, 198, 173, 186, 3,   64,  52,  217, 226, 250,
        124, 123, 5,   202, 38,  147, 118, 126, 255, 82,  85,  212, 207, 206, 59,  227, 47,  16,  58,  17,  182, 189,
        28,  42,  223, 183, 170, 213, 119, 248, 152, 2,   44,  154, 163, 70,  221, 153, 101, 155, 167, 43,  172, 9,
        129, 22,  39,  253, 19,  98,  108, 110, 79,  113, 224, 232, 178, 185, 112, 104, 218, 246, 97,  228, 251, 34,
        242, 193, 238, 210, 144, 12,  191, 179, 162, 241, 81,  51,  145, 235, 249, 14,  239, 107, 49,  192, 214, 31,
        181, 199, 106, 157, 184, 84,  204, 176, 115, 121, 50,  45,  127, 4,   150, 254, 138, 236, 205, 93,  222, 114,
        67,  29,  24,  72,  243, 141, 128, 195, 78,  66,  215, 61,  156, 180};

    // 12 gradients × 2 signs = 24 entries (gx, gy, gz)
    static constexpr std::array<T, 36> gradients = {11, 4,  4,  4,   11, 4,  4,  4,   11, -11, 4,   4,
                                                    -4, 11, 4,  -4,  4,  11, 11, -4,  4,  4,   -11, 4,
                                                    4,  -4, 11, -11, -4, 4,  -4, -11, 4,  -4,  -4,  11};
    using IntergerTy = std::conditional_t<std::is_same_v<T, f32>, i32, i64>;

    auto extrapolate = [&](IntergerTy xsb, IntergerTy ysb, IntergerTy zsb, T dx, T dy, T dz) {
        i32 idx = perm[(perm[(perm[xsb & 255] + ysb) & 255] + zsb) & 255] % 12;
        i32 gi = idx * 3;
        return gradients[gi] * dx + gradients[gi + 1] * dy + gradients[gi + 2] * dz;
    };

    // Input
    T x = xyz.x();
    T y = xyz.y();
    T z = xyz.z();

    // Stretch
    T stretch = (x + y + z) * stretch_3d;
    T xs = x + stretch;
    T ys = y + stretch;
    T zs = z + stretch;

    IntergerTy xsb = (IntergerTy)std::floor(xs);
    IntergerTy ysb = (IntergerTy)std::floor(ys);
    IntergerTy zsb = (IntergerTy)std::floor(zs);

    // Squish back
    T squish = (xsb + ysb + zsb) * squish_3d;
    T dx0 = x - (xsb + squish);
    T dy0 = y - (ysb + squish);
    T dz0 = z - (zsb + squish);

    T value = T(0);

    // Contributions (8 corners)
    for (IntergerTy dx = 0; dx <= 1; ++dx) {
        for (IntergerTy dy = 0; dy <= 1; ++dy) {
            for (IntergerTy dz = 0; dz <= 1; ++dz) {
                T dx1 = dx0 - dx + squish_3d;
                T dy1 = dy0 - dy + squish_3d;
                T dz1 = dz0 - dz + squish_3d;

                T attn = T(2.0) - dx1 * dx1 - dy1 * dy1 - dz1 * dz1;
                if (attn > T(0)) {
                    attn *= attn;
                    value += attn * attn * extrapolate(xsb + dx, ysb + dy, zsb + dz, dx1, dy1, dz1);
                }
            }
        }
    }

    return value / norm_3d; // ~[-1, 1]
}

/// \brief NoiseFn should be a function that takes a Eigen::Vector<T, DIM> and returns a T
/// \param point The point to evaluate the noise at
/// \param noise The noise function to use
/// \param octave The number of octaves to use
/// \param amplitude The amplitude of the noise
/// \param lacunarity The lacunarity of the noise
/// \param gain The gain of the noise
/// \return The noise value
template <typename T, i32 DIM, typename NoiseFn>
std::enable_if_t<is_any_same_v<T, f32, f64> && (DIM == 2 || DIM == 3), T>
fractalNoise(const Eigen::Vector<T, DIM> &point, NoiseFn &&noise, i32 octave, T amplitude = 1.0, T lacunarity = 2.0,
             T gain = 0.5) {
    T value = 0.0;
    T frequency = 1.0;

    for (i32 i = 0; i < octave; i++) {
        value += amplitude * noise(point * frequency);
        frequency *= lacunarity;
        amplitude *= gain;
    }
    return value;
}

/// Ridged fractal noise: produces sharp ridges by folding the noise signal.
/// Output is in [0, ~sum_of_amplitudes] (non-negative).
template <typename T, i32 DIM, typename NoiseFn>
std::enable_if_t<is_any_same_v<T, f32, f64> && (DIM == 2 || DIM == 3), T>
ridgedNoise(const Eigen::Vector<T, DIM> &point, NoiseFn &&noise, i32 octave, T amplitude = 1.0, T lacunarity = 2.0,
            T gain = 0.5) {
    T value = 0.0;
    T frequency = 1.0;

    for (i32 i = 0; i < octave; i++) {
        T n = T(1) - std::abs(noise(point * frequency));
        value += amplitude * n * n;
        frequency *= lacunarity;
        amplitude *= gain;
    }
    return value;
}

/// \brief old fractNoise impl, will be deprecated soon
[[deprecated]] f32 fractalNoiseOld(const Eigen::Vector2f &xy, i32 octave, f32 amplitude, f32 lacunarity, f32 gain);

} // namespace vernon

#endif
