#ifndef BOUNDBOX_H
#define BOUNDBOX_H

#include <eigen3/Eigen/Eigen>
#include <limits>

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

// struct BoundBox {
//    BoundBox();
//    BoundBox(float min_x, float min_y, float min_z, float max_x, float max_y,
//             float max_z);
//    BoundBox(Eigen::Vector3f &min_v, Eigen::Vector3f &max_v);
//    BoundBox(std::vector<Eigen::Vector3f> &points);
//    BoundBox(const BoundBox &box);
//    BoundBox &operator=(const BoundBox &box);
//    void buildBox(std::vector<Eigen::Vector3f> &points);
//    void Union(BoundBox &box);
//    float surfaceArea();
//    Eigen::Vector3f getCenter();
//    bool isInBox(Eigen::Vector3f &point);
//    std::pair<bool, float> intersection(Ray &ray);
//    float innerIntersection(Ray &ray, Eigen::Vector3f &normal);
//    Eigen::Vector3f minVertex;
//    Eigen::Vector3f maxVertex;
//    bool isInit;
//};

class BoundBox {
public:
    BoundBox();
    BoundBox(float min_x, float min_y, float min_z, float max_x, float max_y,
             float max_z);
    BoundBox(Eigen::Vector3f &min_v, Eigen::Vector3f &max_v);
    BoundBox(std::vector<Eigen::Vector3f> &points);
    BoundBox(const BoundBox &box);
    BoundBox &operator=(const BoundBox &box);
    virtual void buildBox(std::vector<Eigen::Vector3f> &points);
    void buildBox(float min_x, float min_y, float min_z, float max_x,
                  float max_y, float max_z);
    virtual void Union(BoundBox &box);
    virtual float surfaceArea();
    Eigen::Vector3f getCenter() { return centroid; }
    virtual bool isInBox(Eigen::Vector3f &point);
    virtual std::pair<bool, float> intersection(Ray &ray);
    virtual std::pair<Eigen::Vector3f, Eigen::Vector3f>
    getNormal(Eigen::Vector3f &point);
    float innerIntersection(Ray &ray, Eigen::Vector3f &normal);
    ~BoundBox() {}
    Eigen::Vector3f minVertex;
    Eigen::Vector3f maxVertex;
    Eigen::Vector3f centroid;
    bool isInit;
};

#endif
