#ifndef SPHERE_BOUNDBOX
#define SPHERE_BOUNDBOX

#include "boundbox.h"

namespace Vernon {

class SphereBoundBox : public BoundBox {
public:
    SphereBoundBox();
    SphereBoundBox(std::vector<Eigen::Vector3f> &points);
    SphereBoundBox(std::unordered_map<int, Eigen::Vector3f> &points);
    SphereBoundBox(const SphereBoundBox &sbb);
    SphereBoundBox &operator=(const SphereBoundBox &sbb);
    void buildBox(std::unordered_map<int, Eigen::Vector3f> &points);
    void buildBox(std::vector<Eigen::Vector3f> &points);
    void Union(BoundBox &box);
    float surfaceArea();
    bool isInBox(Eigen::Vector3f &point);
    std::pair<Eigen::Vector3f, Eigen::Vector3f> getNormal(Eigen::Vector3f &point);
    ~SphereBoundBox() {}
    Intersection intersection(Ray &ray);
    float radius() { return radius_; }

private:
    float radius_;
};

} // namespace Vernon

#endif
