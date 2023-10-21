#include <eigen3/Eigen/Eigen>
#include <iostream>
#include <map>
#include <unordered_map>
using namespace std;
using namespace Eigen;

Eigen::VectorXf test_move() {
    Eigen::VectorXf tmp(5);
    tmp(0) = 1;
    tmp(1) = 3;
    tmp(2) = 2;
    return std::move(tmp);
}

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
    cout << test_move() << endl;
    Eigen::Vector<float, 6> m;
    Eigen::Vector<float, 6> f;
    for (int i = 0; i < 6; ++i) {
        m(i) = i;
        f(i) = 6 - i;
    }
    Eigen::MatrixXf Si(6, 1);
    Eigen::VectorXf qdd(6);
    qdd.setOnes();
    Si.setOnes();
    Eigen::Vector<float, 6> res = Si * qdd.block(0, 0, 1, 1);
    cout << "6x1 x 1 x 1" << endl;
    cout << res << endl;
    std::string_view str = "a very long string";
    std::string_view sub_str = str.substr(0, 4);
    std::string wrapper(sub_str);
    std::cout << "sub str=" << wrapper.c_str() << std::endl;
    return 0;
}
