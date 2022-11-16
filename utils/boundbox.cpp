//#include "basic_shape/object.h"
#include "boundbox.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

BoundBox::BoundBox() {
    isInit = false;
    box_type = AXIS_ALIGNED_BOX;
}

BoundBox::BoundBox(float min_x, float min_y, float min_z, float max_x,
                   float max_y, float max_z) {
    minVertex = Eigen::Vector3f(min_x, min_y, min_z);
    maxVertex = Eigen::Vector3f(max_x, max_y, max_z);
    centroid = (minVertex + maxVertex) / 2.0f;
    box_type = AXIS_ALIGNED_BOX;
    isInit = true;
}

BoundBox::BoundBox(Eigen::Vector3f &min_v, Eigen::Vector3f &max_v) {
    minVertex = min_v;
    maxVertex = max_v;
    centroid = (minVertex + maxVertex) / 2.0f;
    box_type = AXIS_ALIGNED_BOX;
    isInit = true;
}

BoundBox::BoundBox(std::vector<Eigen::Vector3f> &points) {
    buildBox(points);
}

BoundBox::BoundBox(std::unordered_map<int, Eigen::Vector3f> &points) {
    buildBox(points);
}

BoundBox::BoundBox(const BoundBox &box) {
    minVertex = box.minVertex;
    maxVertex = box.maxVertex;
    centroid = box.centroid;
    isInit = box.isInit;
    box_type = box.box_type;
}

BoundBox &BoundBox::operator=(const BoundBox &box) {
    minVertex = box.minVertex;
    maxVertex = box.maxVertex;
    centroid = box.centroid;
    isInit = box.isInit;
    box_type = box.box_type;
    return *this;
}

void BoundBox::buildBox(std::vector<Eigen::Vector3f> &points) {
    float min_x = std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float min_z = std::numeric_limits<float>::max();
    float max_x = -std::numeric_limits<float>::max();
    float max_y = -std::numeric_limits<float>::max();
    float max_z = -std::numeric_limits<float>::max();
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
    centroid = (minVertex + maxVertex) / 2.0f;
    box_type = AXIS_ALIGNED_BOX;
    isInit = true;
}

void BoundBox::buildBox(std::unordered_map<int, Eigen::Vector3f> &points) {
    float min_x = std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float min_z = std::numeric_limits<float>::max();
    float max_x = -std::numeric_limits<float>::max();
    float max_y = -std::numeric_limits<float>::max();
    float max_z = -std::numeric_limits<float>::max();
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
    centroid = (minVertex + maxVertex) / 2.0f;
    box_type = AXIS_ALIGNED_BOX;
    isInit = true;
}

void BoundBox::buildBox(float min_x, float min_y, float min_z, float max_x,
                        float max_y, float max_z) {
    isInit = true;
    minVertex = Eigen::Vector3f(min_x, min_y, min_z);
    maxVertex = Eigen::Vector3f(max_x, max_y, max_z);
    centroid = (minVertex + maxVertex) / 2.0f;
    box_type = AXIS_ALIGNED_BOX;
}

void BoundBox::Union(BoundBox &box) {
    if (isInit == false) {
        minVertex = box.minVertex;
        maxVertex = box.maxVertex;
        isInit = true;
    }
    minVertex.x() =
        (minVertex.x() < box.minVertex.x()) ? minVertex.x() : box.minVertex.x();
    minVertex.y() =
        (minVertex.y() < box.minVertex.y()) ? minVertex.y() : box.minVertex.y();
    minVertex.z() =
        (minVertex.z() < box.minVertex.z()) ? minVertex.z() : box.minVertex.z();
    maxVertex.x() =
        (maxVertex.x() > box.maxVertex.x()) ? maxVertex.x() : box.maxVertex.x();
    maxVertex.y() =
        (maxVertex.y() > box.maxVertex.y()) ? maxVertex.y() : box.maxVertex.y();
    maxVertex.z() =
        (maxVertex.z() > box.maxVertex.z()) ? maxVertex.z() : box.maxVertex.z();
    centroid = (minVertex + maxVertex) / 2.0f;
}

float BoundBox::surfaceArea() {
    if (isInit == false)
        return 0.0f;
    float delta_x = maxVertex.x() - minVertex.x();
    float delta_y = maxVertex.y() - minVertex.y();
    float delta_z = maxVertex.z() - minVertex.z();
    return 2 * delta_x * delta_y + 2 * delta_x * delta_z +
           2 * delta_y * delta_z;
}

bool BoundBox::isInBox(Eigen::Vector3f &point) {
    if (point.x() >= minVertex.x() && point.x() <= maxVertex.x() &&
        point.y() >= minVertex.y() && point.y() <= maxVertex.y() &&
        point.z() >= minVertex.z() && point.z() <= maxVertex.z())
        return true;
    return false;
}

pair<Vector3f, Vector3f> BoundBox::getNormal(Vector3f &point) {
    Vector3f normal_x(minVertex.x() - point.x(), 0.0f, 0.0f);
    Vector3f normal_y(0.0f, minVertex.y() - point.y(), 0.0f);
    Vector3f normal_z(0.0f, 0.0f, minVertex.z() - point.z());
    Vector3f normal;
    float min_x = abs(point.x() - minVertex.x());
    float min_y = abs(point.y() - minVertex.y());
    float min_z = abs(point.z() - minVertex.z());
    float x = abs(point.x() - maxVertex.x());
    float y = abs(point.y() - maxVertex.y());
    float z = abs(point.z() - maxVertex.z());
    if (x < min_x) {
        min_x = x;
        normal_x = Vector3f(maxVertex.x() - point.x(), 0.0f, 0.0f);
    }
    if (y < min_y) {
        min_y = y;
        normal_y = Vector3f(0.0f, maxVertex.y() - point.y(), 0.0f);
    }
    if (z < min_z) {
        min_z = z;
        normal_z = Vector3f(0.0f, 0.0f, maxVertex.z() - point.z());
    }
    normal = normal_x;
    if (min_y < min_x) {
        normal = normal_y;
        min_x = min_y;
    }
    if (min_z < min_x) {
        normal = normal_z;
        min_x = min_z;
    }
    return pair<Vector3f, Vector3f>(normal, normal.normalized());
}

Intersection BoundBox::intersection(Ray &ray) {
    float lowt = 0.0f;
    float t;
    bool hit = false;
    Eigen::Vector3f hitpoint;

    if (isInBox(ray.position)) {
        return Intersection{true, 0};
    }

    // Check each face in turn, only check closest 3
    // Min x
    if (ray.position.x() <= minVertex.x() && ray.direction.x() > 0) {
        t = (minVertex.x() - ray.position.x()) / ray.direction.x();
        if (t >= 0) {
            // Substitute t back into ray and check bounds and dist
            hitpoint = ray.position + ray.direction * t;
            if (hitpoint.y() >= minVertex.y() &&
                hitpoint.y() <= maxVertex.y() &&
                hitpoint.z() >= minVertex.z() &&
                hitpoint.z() <= maxVertex.z() && (!hit || t < lowt)) {
                hit = true;
                lowt = t;
            }
        }
    }
    // Max x
    if (ray.position.x() >= maxVertex.x() && ray.direction.x() < 0) {
        t = (maxVertex.x() - ray.position.x()) / ray.direction.x();
        if (t >= 0) {
            // Substitute t back into ray and check bounds and dist
            hitpoint = ray.position + ray.direction * t;
            if (hitpoint.y() >= minVertex.y() &&
                hitpoint.y() <= maxVertex.y() &&
                hitpoint.z() >= minVertex.z() &&
                hitpoint.z() <= maxVertex.z() && (!hit || t < lowt)) {
                hit = true;
                lowt = t;
            }
        }
    }
    // Min y
    if (ray.position.y() <= minVertex.y() && ray.direction.y() > 0) {
        t = (minVertex.y() - ray.position.y()) / ray.direction.y();
        if (t >= 0) {
            // Substitute t back into ray and check bounds and dist
            hitpoint = ray.position + ray.direction * t;
            if (hitpoint.x() >= minVertex.x() &&
                hitpoint.x() <= maxVertex.x() &&
                hitpoint.z() >= minVertex.z() &&
                hitpoint.z() <= maxVertex.z() && (!hit || t < lowt)) {
                hit = true;
                lowt = t;
            }
        }
    }
    // Max y
    if (ray.position.y() >= maxVertex.y() && ray.direction.y() < 0) {
        t = (maxVertex.y() - ray.position.y()) / ray.direction.y();
        if (t >= 0) {
            // Substitute t back into ray and check bounds and dist
            hitpoint = ray.position + ray.direction * t;
            if (hitpoint.x() >= minVertex.x() &&
                hitpoint.x() <= maxVertex.x() &&
                hitpoint.z() >= minVertex.z() &&
                hitpoint.z() <= maxVertex.z() && (!hit || t < lowt)) {
                hit = true;
                lowt = t;
            }
        }
    }
    // Min z
    if (ray.position.z() <= minVertex.z() && ray.direction.z() > 0) {
        t = (minVertex.z() - ray.position.z()) / ray.direction.z();
        if (t >= 0) {
            // Substitute t back into ray and check bounds and dist
            hitpoint = ray.position + ray.direction * t;
            if (hitpoint.x() >= minVertex.x() &&
                hitpoint.x() <= maxVertex.x() &&
                hitpoint.y() >= minVertex.y() &&
                hitpoint.y() <= maxVertex.y() && (!hit || t < lowt)) {
                hit = true;
                lowt = t;
            }
        }
    }
    // Max z
    if (ray.position.z() >= maxVertex.z() && ray.direction.z() < 0) {
        t = (maxVertex.z() - ray.position.z()) / ray.direction.z();
        if (t >= 0) {
            // Substitute t back into ray and check bounds and dist
            hitpoint = ray.position + ray.direction * t;
            if (hitpoint.x() >= minVertex.x() &&
                hitpoint.x() <= maxVertex.x() &&
                hitpoint.y() >= minVertex.y() &&
                hitpoint.y() <= maxVertex.y() && (!hit || t < lowt)) {
                hit = true;
                lowt = t;
            }
        }
    }
    return Intersection{hit, lowt};
}

float BoundBox::innerIntersection(Ray &ray, Eigen::Vector3f &normal) {
    float t[6];
    t[0] = (maxVertex.x() - ray.position.x()) / ray.direction.x();
    t[1] = (maxVertex.y() - ray.position.y()) / ray.direction.y();
    t[2] = (maxVertex.z() - ray.position.z()) / ray.direction.z();
    t[3] = (minVertex.x() - ray.position.x()) / ray.direction.x();
    t[4] = (minVertex.y() - ray.position.y()) / ray.direction.y();
    t[5] = (minVertex.z() - ray.position.z()) / ray.direction.z();
    int index = 0;
    float minT = std::numeric_limits<float>::max();
    for (int i = 0; i < 6; ++i) {
        if (std::abs(t[i]) < minT) {
            index = i;
            minT = abs(t[i]);
        }
    }
    if (index % 3 == 0) {
        normal = (index / 3) ? Eigen::Vector3f(-1.0f, 0.0f, 0.0f)
                             : Eigen::Vector3f(1.0f, 0.0f, 0.0f);
    } else if (index % 3 == 1) {
        normal = (index / 3) ? Eigen::Vector3f(0.0f, -1.0f, 0.0f)
                             : Eigen::Vector3f(0.0f, 1.0f, 0.0f);
    } else {
        normal = (index / 3) ? Eigen::Vector3f(0.0f, 0.0f, -1.0f)
                             : Eigen::Vector3f(0.0f, 0.0f, 1.0f);
    }
    return (t[index] * ray.direction).norm();
}

}
