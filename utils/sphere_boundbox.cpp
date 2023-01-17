#include "sphere_boundbox.h"
#include <cmath>
using namespace std;
using namespace Eigen;

namespace Vernon {

SphereBoundBox::SphereBoundBox() : BoundBox() { box_type = SPHERE_BOX; }

SphereBoundBox::SphereBoundBox(vector<Vector3f> &points) : BoundBox(points) {
    float diameter = maxVertex.x() - minVertex.x();
    float range_y = maxVertex.y() - minVertex.y();
    float range_z = maxVertex.z() - minVertex.z();
    if (diameter > range_y)
        diameter = range_y;
    if (diameter > range_z)
        diameter = range_z;
    radius_ = diameter / 2.0f;
    box_type = SPHERE_BOX;
}

SphereBoundBox::SphereBoundBox(unordered_map<int, Vector3f> &points) : BoundBox(points) {
    float diameter = maxVertex.x() - minVertex.x();
    float range_y = maxVertex.y() - minVertex.y();
    float range_z = maxVertex.z() - minVertex.z();
    if (diameter > range_y)
        diameter = range_y;
    if (diameter > range_z)
        diameter = range_z;
    radius_ = diameter / 2.0f;
    box_type = SPHERE_BOX;
}

SphereBoundBox::SphereBoundBox(const SphereBoundBox &sbb) {
    minVertex = sbb.minVertex;
    maxVertex = sbb.maxVertex;
    centroid = sbb.centroid;
    radius_ = sbb.radius_;
    isInit = sbb.isInit;
    box_type = sbb.box_type;
}

SphereBoundBox &SphereBoundBox::operator=(const SphereBoundBox &sbb) {
    minVertex = sbb.minVertex;
    maxVertex = sbb.maxVertex;
    centroid = sbb.centroid;
    radius_ = sbb.radius_;
    isInit = sbb.isInit;
    box_type = sbb.box_type;
    return *this;
}

void SphereBoundBox::buildBox(unordered_map<int, Vector3f> &points) {
    BoundBox::buildBox(points);
    float diameter = maxVertex.x() - minVertex.x();
    float range_y = maxVertex.y() - minVertex.y();
    float range_z = maxVertex.z() - minVertex.z();
    if (diameter > range_y)
        diameter = range_y;
    if (diameter > range_z)
        diameter = range_z;
    radius_ = diameter / 2.0f;
    box_type = SPHERE_BOX;
}

void SphereBoundBox::buildBox(vector<Vector3f> &points) {
    BoundBox::buildBox(points);
    float diameter = maxVertex.x() - minVertex.x();
    float range_y = maxVertex.y() - minVertex.y();
    float range_z = maxVertex.z() - minVertex.z();
    if (diameter > range_y)
        diameter = range_y;
    if (diameter > range_z)
        diameter = range_z;
    radius_ = diameter / 2.0f;
    box_type = SPHERE_BOX;
}

void SphereBoundBox::Union(BoundBox &box) {
    BoundBox::Union(box);
    float diameter = maxVertex.x() - minVertex.x();
    float range_y = maxVertex.y() - minVertex.y();
    float range_z = maxVertex.z() - minVertex.z();
    if (diameter > range_y)
        diameter = range_y;
    if (diameter > range_z)
        diameter = range_z;
    radius_ = diameter / 2.0f;
    box_type = SPHERE_BOX;
}

float SphereBoundBox::surfaceArea() { return 4.0 * pow(radius_, 2.0) * M_PI; }

bool SphereBoundBox::isInBox(Vector3f &point) {
    bool is_in_box = (point - centroid).norm() < radius_;
    return is_in_box;
}

pair<Vector3f, Vector3f> SphereBoundBox::getNormal(Vector3f &point) {
    Vector3f normal = (point - centroid).normalized();
    Vector3f dist = centroid + radius_ * normal - point;
    return pair<Vector3f, Vector3f>(dist, normal);
}

Intersection SphereBoundBox::intersection(Ray &ray) {
    if (isInBox(ray.position)) {
        return Intersection{true, 0};
    }
    return Intersection{true, 0};
}

} // namespace Vernon
