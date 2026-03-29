#ifndef IMPLICIT_SURFACE
#define IMPLICIT_SURFACE

#include <Eigen/Eigen>
#include <cmath>

namespace vernon {
namespace geometry {

class ImplicitSurface {
public:
    ImplicitSurface() {}
    virtual float compute(const Eigen::Vector3f &v) { return 0.0; }
    virtual ~ImplicitSurface() {}
};

enum class RBFMethod { ThinPlateSpline, Multiquad, Biharmonic, Triharmonic };

inline float RBFfunction(RBFMethod mode, float r) {
    float res = 0.0f;
    switch (mode) {
    case RBFMethod::ThinPlateSpline:
        res = std::pow(r, 2) * std::log(r);
        break;
    case RBFMethod::Multiquad:
        res = std::sqrt(std::pow(r, 2) * std::pow(0.1, 2));
        break;
    case RBFMethod::Biharmonic:
        res = r;
        break;
    case RBFMethod::Triharmonic:
        res = std::pow(r, 3);
        break;
    default:
        break;
    }
    return res;
}

class RBFSurface : public ImplicitSurface {
public:
    RBFSurface(RBFMethod m, Eigen::VectorXf &l, std::vector<Eigen::Vector3f> &x, std::vector<Eigen::Vector3f> &n) {
        mode = m;
        lambda = l;
        points = x;
        normals = n;
    }
    float compute(const Eigen::Vector3f &v) {
        int idx = 0;
        float minDist = (v - points[0]).lpNorm<1>();
        for (size_t i = 1; i < normals.size(); ++i) {
            float dist = (v - points[i]).lpNorm<1>();
            if (dist < minDist) {
                minDist = dist;
                idx = i;
            }
        }
        if (minDist > 0.2) {
            return NAN;
        }
        size_t n = lambda.size();
        float px = lambda[n - 4] + lambda[n - 3] * v(0) + lambda[n - 2] * v(1) + lambda[n - 1] * v(2);
        float rbf_sum = 0;
        for (size_t i = 0; i < points.size(); ++i) {
            float r = (v - points[i]).lpNorm<1>();
            rbf_sum += lambda[i] * RBFfunction(mode, r);
        }
        return rbf_sum + px;
    }

private:
    float HausdorffDistance(Eigen::Vector3f &v) {
        float minDist = (v - points[0]).lpNorm<1>();
        for (size_t i = 1; i < normals.size(); ++i) {
            float dist = abs((v - points[i]).lpNorm<1>());
            minDist = (dist < minDist) ? dist : minDist;
        }
        return minDist;
    }
    Eigen::VectorXf lambda;
    std::vector<Eigen::Vector3f> points;
    std::vector<Eigen::Vector3f> normals;
    RBFMethod mode;
};

class SDFSurface : public ImplicitSurface {
public:
    SDFSurface(std::vector<Eigen::Vector3f> &c, std::vector<Eigen::Vector3f> &n) {
        centers = c;
        normals = n;
    }
    float compute(const Eigen::Vector3f &v) {
        size_t n = centers.size();
        int idx = 0;
        float minDist = (v - centers[0]).lpNorm<1>();
        for (size_t i = 1; i < n; ++i) {
            float dist = (v - centers[i]).lpNorm<1>();
            if (dist < minDist) {
                minDist = dist;
                idx = i;
            }
        }
        float distance = (v - centers[idx]).dot(normals[idx]);
        // Eigen::Vector3f z = v - distance * normals[idx];
        // if(HausdorffDistance(z) < 0.2){
        //     return distance;
        // }else
        //     return NAN;
        if (minDist < 0.2) {
            return distance;
        } else
            return NAN;
    }

private:
    float HausdorffDistance(Eigen::Vector3f &v) {
        float minDist = (v - centers[0]).lpNorm<1>();
        for (size_t i = 1; i < centers.size(); ++i) {
            float dist = abs((v - centers[i]).lpNorm<1>());
            minDist = (dist < minDist) ? dist : minDist;
        }
        return minDist;
    }
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector3f> centers;
};

} // namespace geometry
} // namespace vernon

#endif
