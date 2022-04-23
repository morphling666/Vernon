#include "sphere_boundbox.h"
#include <cmath>
using namespace std;
using namespace Eigen;

SphereBoundBox::SphereBoundBox() : BoundBox() {}
SphereBoundBox::SphereBoundBox(vector<Vector3f> &points) : BoundBox(points) {
    float diameter = maxVertex.x() - minVertex.x();
    float range_y = maxVertex.y() - minVertex.y();
    float range_z = maxVertex.z() - minVertex.z();
    if (diameter > range_y)
        diameter = range_y;
    if (diameter > range_z)
        diameter = range_z;
    radius = diameter / 2.0f;
}

SphereBoundBox::SphereBoundBox(const SphereBoundBox &sbb) {
    minVertex = sbb.minVertex;
    maxVertex = sbb.maxVertex;
    centroid = sbb.centroid;
    radius = sbb.radius;
    isInit = sbb.isInit;
}

SphereBoundBox &SphereBoundBox::operator=(const SphereBoundBox &sbb) {
    minVertex = sbb.minVertex;
    maxVertex = sbb.maxVertex;
    centroid = sbb.centroid;
    radius = sbb.radius;
    isInit = sbb.isInit;
    return *this;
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
    radius = diameter / 2.0f;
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
    radius = diameter / 2.0f;
}

float SphereBoundBox::surfaceArea() { return 4.0 * pow(radius, 2.0) * M_PI; }

bool SphereBoundBox::isInBox(Vector3f &point) {
    bool is_in_box = (point - centroid).lpNorm<1>() < radius;
    return is_in_box;
}

pair<Vector3f, Vector3f> SphereBoundBox::getNormal(Vector3f &point) {
    Vector3f normal = (point - centroid).normalized();
    Vector3f dist = centroid + radius * normal - point;
    return pair<Vector3f, Vector3f>(dist, normal);
}

pair<bool, float> SphereBoundBox::intersection(Ray &ray) {
    if (isInBox(ray.position)) {
        return pair<bool, float>(true, 0);
    }
    return pair<bool, float>(true, 0);
}
