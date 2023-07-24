#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <map>
#include <unordered_map>
using namespace std;
using namespace Eigen;

int main() {
    Eigen::Vector3f e1(1.0, 0.0, 0.0);
    Vector3f e2(0.0, 1.0, 0.0);
    Vector3f normal(0.0, 0.0, 1.0);

    Vector3f dir(0.6, 0.7, 0.5);
    Vector3f target_normal = dir.normalized();
    float cos_theta = target_normal.dot(normal) / (normal.norm() * target_normal.norm());
    float sin_theta = sqrt(1.0 - cos_theta * cos_theta);
    Vector3f axis = normal.cross(target_normal).normalized();
    Vector3f e1_rot = e1 * cos_theta + axis.cross(e1) * sin_theta + axis.dot(e1) * axis * (1.0 - cos_theta);
    e1_rot.normalize();
    cout << e1_rot.norm() << endl;
    cout << e1_rot.dot(e1) << " " << normal.dot(target_normal) << endl;
    cout << e1_rot.dot(target_normal) << endl;

    Vector2f vec2d = dir.head<2>();
    cout << vec2d << endl;
    return 0;
}
