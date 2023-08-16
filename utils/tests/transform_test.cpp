#include "utils/transform.h"
#include <iostream>
using namespace Vernon;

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
struct TestTransform {
    TestTransform(const std::string &n) : _name(n) {
        // position = Eigen::Vector3f(2.0, 1.5, 1.5);
        transform = Utils::Transform(
            Eigen::Vector3f(1.0, 1.2, 2.0), Eigen::Vector3f(std::cos(M_PI / 6), std::sin(M_PI / 6), 0.0),
            Eigen::Vector3f(-std::sin(M_PI / 6), std::cos(M_PI / 6), 0.0), Eigen::Vector3f(0.0, 0.0, 1.0));
        position.setZero();
    }
    void generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transform &ref_coord) {
        std::cout << "prev position=" << position << std::endl;
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(position);
        Eigen::Vector4f tmp_pos(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
        tmp_pos = trans * tmp_pos;
        position = ref_coord.mapFromLocalToWorldPosition(tmp_pos.head<3>());
        std::cout << "after position=" << position << std::endl;
    }
    std::string name() const { return _name; }
    std::string _name;
    Utils::Transform transform;
    Eigen::Vector3f position;
};

void rotateAxis(Utils::Transform &transform, Eigen::Matrix4f &trans) {
    Eigen::Vector4f axis_x(0, 0, 0, 0);
    Eigen::Vector4f axis_y(0, 0, 0, 0);
    Eigen::Vector4f axis_z(0, 0, 0, 0);
    axis_x.head<3>() = transform.axis_x;
    axis_y.head<3>() = transform.axis_y;
    axis_z.head<3>() = transform.axis_z;
    axis_x = trans * axis_x;
    axis_y = trans * axis_y;
    axis_z = trans * axis_z;
    transform.axis_x = axis_x.head<3>();
    transform.axis_y = axis_y.head<3>();
    transform.axis_z = axis_z.head<3>();
}

int main() {
    Utils::Transform transform(
        Eigen::Vector3f(1.0, 1.2, 2.0), Eigen::Vector3f(std::cos(M_PI / 6), std::sin(M_PI / 6), 0.0),
        Eigen::Vector3f(-std::sin(M_PI / 6), std::cos(M_PI / 6), 0.0), Eigen::Vector3f(0.0, 0.0, 1.0));
    std::shared_ptr<TestTransform> obj = std::make_shared<TestTransform>("test");
    Utils::TransformTreeSystem<TestTransform> system;
    system.addNode(obj);
    srand((unsigned)time(NULL));
    for (int i = 0; i < 1000; ++i) {
        int axis_index = rand() % 3;
        float angle = (rand() % 256) / 50.0;
        Eigen::Vector3f local_axis(0, 0, 0);
        // std::cout<<"index="<<axis_index<<std::endl;
        local_axis(axis_index) = 1;
        Eigen::Vector3f axis;
        if (axis_index == 0)
            axis = transform.axis_x;
        else if (axis_index == 1)
            axis = transform.axis_y;
        else
            axis = transform.axis_z;
        // std::cout<<"local_axis="<<local_axis<<",axis="<<axis<<std::endl;
        Eigen::Matrix4f local_trans = Utils::rotate<float>(Eigen::Matrix4f::Identity(), angle, local_axis);
        Eigen::Matrix4f trans = Utils::rotate<float>(Eigen::Matrix4f::Identity(), angle, axis);
        Eigen::Matrix4f m44 = Eigen::Matrix4f::Identity();
        Eigen::Matrix3f m33 = transform.getWorldRotation().transpose();
        std::cout << "m33=" << m33 << std::endl;
        m44.block(0, 0, 3, 3) = m33;
        // std::cout<<"g trans="<<trans<<",l trnas="<<m44.transpose()*local_trans*m44<<std::endl;
        std::cout << "error=" << trans - m44.transpose() * local_trans * m44 << std::endl;
        // system.generalTransformWithRefCoord("test", local_trans, transform);
        rotateAxis(transform, trans);
    }
    return 0;
}
