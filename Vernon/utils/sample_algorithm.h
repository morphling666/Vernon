#ifndef SAMPLEALGORITHM_H
#define SAMPLEALGORITHM_H

#include "utils/numeric.h"
#include <Eigen/Eigen>
#include <random>

namespace vernon {
namespace utils {

struct SamplePoint {
    Eigen::Vector3f points;
    float pdf;
};

class DefaultPRNG {
public:
    DefaultPRNG() = default;
    explicit DefaultPRNG(unsigned int seed) : seed_(seed) {}
    inline float randomFloat() {
        seed_ *= 521167;
        uint32_t a = (seed_ & 0x007fffff) | 0x40000000;
        // remap to 0..1
        return 0.5f * (*((float *)&a) - 2.0f);
    }
    inline uint32_t randomInt(uint32_t maxInt) { return uint32_t(randomFloat() * maxInt); }
    inline uint32_t getSeed() const { return seed_; }

private:
    uint32_t seed_ = 7133167;
};

struct Grid2D {
    Grid2D(const Eigen::Vector2f &range_x, const Eigen::Vector2f &range_y, float cellSize) : cellSize_(cellSize) {
        const float width = range_x.y() - range_x.x();
        const float height = range_y.y() - range_y.x();

        range_x_ = range_x;
        range_y_ = range_y;

        w_ = (int)ceil(width / cellSize);
        h_ = (int)ceil(height / cellSize);

        grid_.resize(h_);
        for (auto i = grid_.begin(); i != grid_.end(); i++) {
            i->resize(w_);
        }
    }
    void insert(const Eigen::Vector2f &p) {
        int x = (int)((p.x() - range_x_.x()) / cellSize_);
        int y = (int)((p.y() - range_y_.x()) / cellSize_);
        grid_[x][y] = p;
    }
    bool isInNeighbourhood(const Eigen::Vector2f &point, float minDist, float cellSize) {
        int x = (int)((point.x() - range_x_.x()) / cellSize_);
        int y = (int)((point.y() - range_y_.x()) / cellSize_);
        // number of adjucent cells to look for neighbour points
        const int D = 5;

        // scan the neighbourhood of the point in the grid
        for (int i = x - D; i <= x + D; i++) {
            for (int j = y - D; j <= y + D; j++) {
                if (i >= 0 && i < w_ && j >= 0 && j < h_) {
                    const Eigen::Vector2f P = grid_[i][j];

                    if ((P - point).norm() < minDist)
                        return true;
                }
            }
        }

        return false;
    }

private:
    int w_;
    int h_;
    float cellSize_;
    Eigen::Vector2f range_x_;
    Eigen::Vector2f range_y_;
    std::vector<std::vector<Eigen::Vector2f>> grid_;
};

class SampleAlgorithm {
public:
    SampleAlgorithm();
    static float Rand1(float p);
    static float fract(float v);
    static Eigen::Vector3f fract(Eigen::Vector3f &v);
    static float InitRand(Eigen::Vector2f &uv);
    static Eigen::Vector2f Rand2(float p);
    static std::vector<SamplePoint> SampleHemisphereCos(int sample_num);
    static Eigen::Vector2f Hammersley(uint32_t i, uint32_t N);
    static void LocalBasis(Eigen::Vector3f &n, Eigen::Vector3f &b1, Eigen::Vector3f &b2);
    static std::vector<Eigen::Vector2f> PoissonDiskSampling2D(const Eigen::Vector2f &range_x,
                                                              const Eigen::Vector2f &range_y, float r, int k = 30);
};

} // namespace utils
} // namespace vernon

#endif // SAMPLEALGORITHM_H
