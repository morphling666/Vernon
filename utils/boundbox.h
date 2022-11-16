#ifndef BOUNDBOX_H
#define BOUNDBOX_H

#include <eigen3/Eigen/Eigen>
#include <unordered_map>
#include <limits>

namespace Vernon {

struct Ray {
    Ray() {}
    Ray(Eigen::Vector3f &pos, Eigen::Vector3f &dir)
        : position(pos), direction(dir) {}
    Eigen::Vector3f position;
    Eigen::Vector3f direction;
};

struct Intersection {
    bool is_hit = false;
    float t = 0.0f;
};

enum BoundBoxType { AXIS_ALIGNED_BOX, SPHERE_BOX };

class BoundBox {
public:
    BoundBox();
    BoundBox(float min_x, float min_y, float min_z, float max_x, float max_y,
             float max_z);
    BoundBox(Eigen::Vector3f &min_v, Eigen::Vector3f &max_v);
    BoundBox(std::vector<Eigen::Vector3f> &points);
    BoundBox(std::unordered_map<int, Eigen::Vector3f> &points);
    BoundBox(const BoundBox &box);
    BoundBox &operator=(const BoundBox &box);
    float width() { return maxVertex.x() - minVertex.x(); }
    float height() { return maxVertex.y() - minVertex.y(); }
    float depth() { return maxVertex.z() - minVertex.z(); }
    virtual void buildBox(std::vector<Eigen::Vector3f> &points);
    virtual void buildBox(std::unordered_map<int, Eigen::Vector3f> &points);
    void buildBox(float min_x, float min_y, float min_z, float max_x,
                  float max_y, float max_z);
    virtual void Union(BoundBox &box);
    virtual float surfaceArea();
    Eigen::Vector3f getCenter() { return centroid; }
    std::unique_ptr<std::vector<BoundBox>> getOctNodes() {
        std::unique_ptr<std::vector<BoundBox>> boxes(new std::vector<BoundBox>());
        float mid_x = (minVertex.x() + maxVertex.x()) / 2.0;
        float mid_y = (minVertex.y() + maxVertex.y()) / 2.0;
        float mid_z = (minVertex.z() + maxVertex.z()) / 2.0;
        Eigen::Vector3f min_vert;
        Eigen::Vector3f max_vert;
        // 0
        min_vert = Eigen::Vector3f(minVertex.x(), mid_y, mid_z);
        max_vert = Eigen::Vector3f(mid_x, maxVertex.y(), maxVertex.z());
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 1
        min_vert = Eigen::Vector3f(minVertex.x(), mid_y, minVertex.z());
        max_vert = Eigen::Vector3f(mid_x, maxVertex.y(), mid_z);
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 2
        min_vert = Eigen::Vector3f(mid_x, mid_y, mid_z);
        max_vert = Eigen::Vector3f(maxVertex.x(), maxVertex.y(), maxVertex.z());
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 3
        min_vert = Eigen::Vector3f(mid_x, mid_y, minVertex.z());
        max_vert = Eigen::Vector3f(maxVertex.x(), maxVertex.y(), mid_z);
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 4
        min_vert = Eigen::Vector3f(minVertex.x(), minVertex.y(), mid_z);
        max_vert = Eigen::Vector3f(mid_x, mid_y, maxVertex.z());
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 5
        min_vert = Eigen::Vector3f(minVertex.x(), minVertex.y(), minVertex.z());
        max_vert = Eigen::Vector3f(mid_x, mid_y, mid_z);
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 6
        min_vert = Eigen::Vector3f(mid_x, minVertex.y(), mid_z);
        max_vert = Eigen::Vector3f(maxVertex.x(), mid_y, maxVertex.z());
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        // 7
        min_vert = Eigen::Vector3f(mid_x, minVertex.y(), minVertex.z());
        max_vert = Eigen::Vector3f(maxVertex.x(), mid_y, mid_z);
        boxes->emplace_back(BoundBox(minVertex, maxVertex));
        return boxes;
    }
    virtual bool isInBox(Eigen::Vector3f &point);
    virtual Intersection intersection(Ray &ray);
    virtual std::pair<Eigen::Vector3f, Eigen::Vector3f>
    getNormal(Eigen::Vector3f &point);
    float innerIntersection(Ray &ray, Eigen::Vector3f &normal);
    virtual ~BoundBox() {}
    BoundBoxType box_type;
    Eigen::Vector3f centroid;
    bool isInit;
    Eigen::Vector3f minVertex;
    Eigen::Vector3f maxVertex;
};

}

#endif
