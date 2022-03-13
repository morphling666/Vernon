#ifndef BVH_H
#define BVH_H

#include <eigen3/Eigen/Eigen>
#include <float.h>
#include <vector>

struct BoundBox {
public:
    BoundBox() = default;
    BoundBox(float min_x, float min_y, float min_z, float max_x, float max_y,
             float max_z) {
        minVertex = Eigen::Vector3f(min_x, min_y, min_z);
        maxVertex = Eigen::Vector3f(max_x, max_y, max_z);
    }
    BoundBox(Eigen::Vector3f &min_v, Eigen::Vector3f &max_v) {
        minVertex = min_v;
        maxVertex = max_v;
    }
    BoundBox(std::vector<Eigen::Vector3f> &points) {
        float min_x = std::numeric_limits<float>::max();
        float min_y = std::numeric_limits<float>::max();
        float min_z = std::numeric_limits<float>::max();
        float max_x = std::numeric_limits<float>::min();
        float max_y = std::numeric_limits<float>::min();
        float max_z = std::numeric_limits<float>::min();
        for (size_t i = 0; i < points.size(); ++i) {
            min_x = (points[i](0) < min_x) ? points[i](0) : min_x;
            min_y = (points[i](1) < min_y) ? points[i](1) : min_y;
            min_z = (points[i](2) < min_z) ? points[i](2) : min_z;
            max_x = (points[i](0) > max_x) ? points[i](0) : max_x;
            max_y = (points[i](1) > max_y) ? points[i](1) : max_y;
            max_z = (points[i](2) > max_z) ? points[i](2) : max_z;
        }
        minVertex = Eigen::Vector3f(min_x, min_y, min_z);
        maxVertex = Eigen::Vector3f(max_x, max_y, max_z);
    }
    Eigen::Vector3f &getMinVertex() { return minVertex; }
    Eigen::Vector3f &getMaxVertex() { return maxVertex; }

private:
    Eigen::Vector3f minVertex;
    Eigen::Vector3f maxVertex;
};

class BVH {
public:
    BVH();
};

#endif // BVH_H
