//#include "utils/transform.h"
#include "utils/utils.h"
#include <iostream>
// using namespace glm;
// using namespace Eigen;
// using namespace Vernon;
template <typename T> Eigen::Matrix3<T> getRotation(T roll, T pitch, T yaw) {
    Eigen::AngleAxis<T> rollAngle(roll, Eigen::Vector3<T>::UnitX());
    Eigen::AngleAxis<T> pitchAngle(pitch, Eigen::Vector3<T>::UnitY());
    Eigen::AngleAxis<T> yawAngle(yaw, Eigen::Vector3<T>::UnitZ());

    Eigen::Quaternion<T> q = yawAngle * pitchAngle * rollAngle;

    return q.matrix();
}

// int main() {
//    VernonMatrix4 trans(VernonMatrix4::Identity());
//    //    trans = TransformUtils::rotate(trans, TransformUtils::radians(45), Vector3f(1.0, 1.0, 1.0));
//    //    trans = TransformUtils::translate(trans, Vector3f(1.0, 2.0, 1.5));
//    //    trans = TransformUtils::scale(trans, Vector3f(1.0, 2.0, 1.5));
//    // trans = TransformUtils::perspective(Vernon::Transform::radians(45.f), 1.0f, 0.1f, 1000.0f);
//    // trans = TransformUtils::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
//    // trans = TransformUtils::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
//    trans = TransformUtils::lookAt(Vector3f(1.0, 2.0, 1.0), Vector3f(0.5, 0.5, -1.5), Vector3f(0.0, 1.0, 0.0));
//    // std::cout << trans.getRotation() << std::endl;
//    Vector4f res(2.0, 4.5, 11.5, 1.0);
//    std::cout << trans << std::endl;
//    std::cout << "==================" << std::endl;
//    glm::mat4 glm_tans(1.0);
//    //    glm_tans = glm::rotate(glm_tans, glm::radians(45.f), glm::vec3(1.0, 1.0, 1.0));
//    //    glm_tans = glm::translate(glm_tans, glm::vec3(1.0, 2.0, 1.5));
//    //    glm_tans = glm::scale(glm_tans, glm::vec3(1.0, 2.0, 1.5));
//    // glm_tans = glm::perspective(glm::radians(45.f), 1.0f, 0.1f, 1000.0f);
//    // glm_tans = glm::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
//    // glm_tans = glm::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
//    glm_tans = glm::lookAt(glm::vec3(1.0, 2.0, 1.0), glm::vec3(0.5, 0.5, -1.5), glm::vec3(0.0, 1.0, 0.0));
//    // glm::vec4 glm_res(2.0, 4.5, 11.5, 1.0);
//    // Vernon::printVector(glm_tans * glm_res);
//    Vernon::printMatrix(glm_tans);
//    VernonMatrix4 test_trans = TransformUtils::translate(VernonMatrix4::Identity(), Vector3f(1.0, 2.0, 1.5));
//    VernonMatrix4 test_rot =
//        TransformUtils::rotate(VernonMatrix4::Identity(), TransformUtils::radians(45), Vector3f(1.0, 1.0, 1.0));
//    VernonMatrix4 test_sc = TransformUtils::scale(VernonMatrix4::Identity(), Vector3f(1.0, 2.0, 1.5));
//    VernonMatrix4 test_transform = test_trans * test_rot * test_sc;
//    std::cout << "test rotation=" << test_rot << std::endl;
//    std::cout << "after transform=" << test_trans * test_rot << std::endl;
//    std::cout << "after scale=" << test_transform << std::endl;
//    Eigen::Vector3f translate_vec(test_transform(0, 3), test_transform(1, 3), test_transform(2, 3));

//    Eigen::Vector3f scale_vec;
//    Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
//    for (int i = 0; i < 3; ++i) {
//        for (int j = 0; j < 3; ++j) {
//            rotation(i, j) = test_transform(i, j);
//        }
//    }
//    std::cout << "inter rotation=" << rotation << std::endl;
//    for (int i = 0; i < 3; ++i) {
//        scale_vec(i) = std::sqrt(rotation(0, i) * rotation(0, i) + rotation(1, i) * rotation(1, i) +
//                                 rotation(2, i) * rotation(2, i));
//    }
//    for (int i = 0; i < 3; ++i) {
//        for (int j = 0; j < 3; ++j) {
//            rotation(i, j) = rotation(i, j) / scale_vec(j);
//        }
//    }
//    std::cout << "translate=" << translate_vec << std::endl;
//    std::cout << "rotation=" << rotation << std::endl;
//    std::cout << "scale=" << scale_vec << std::endl;
//    return 0;
//}

int main() {
    Eigen::Vector3f rpy(0, 0.04, 0);
    std::cout << getRotation(rpy(0), rpy(1), rpy(2)) << std::endl;
    return 0;
}
