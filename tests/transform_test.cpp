#include <iostream>
#include "utils/transform.h"
#include "utils/utils.h"
using namespace glm;
using namespace Eigen;
using namespace Vernon;


int main() {
    VernonMatrix4 trans(VernonMatrix4::Identity());
//    trans = TransformUtils::rotate(trans, TransformUtils::radians(45), Vector3f(1.0, 1.0, 1.0));
//    trans = TransformUtils::translate(trans, Vector3f(1.0, 2.0, 1.5));
//    trans = TransformUtils::scale(trans, Vector3f(1.0, 2.0, 1.5));
    //trans = TransformUtils::perspective(Vernon::Transform::radians(45.f), 1.0f, 0.1f, 1000.0f);
    //trans = TransformUtils::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    // trans = TransformUtils::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans = TransformUtils::lookAt(Vector3f(1.0, 2.0, 1.0), Vector3f(0.5, 0.5, -1.5), Vector3f(0.0, 1.0, 0.0));
    //std::cout << trans.getRotation() << std::endl;
    Vector4f res(2.0, 4.5, 11.5, 1.0);
    std::cout << trans << std::endl;
    std::cout << "=================="<< std::endl;
    glm::mat4 glm_tans(1.0);
//    glm_tans = glm::rotate(glm_tans, glm::radians(45.f), glm::vec3(1.0, 1.0, 1.0));
//    glm_tans = glm::translate(glm_tans, glm::vec3(1.0, 2.0, 1.5));
//    glm_tans = glm::scale(glm_tans, glm::vec3(1.0, 2.0, 1.5));
    //glm_tans = glm::perspective(glm::radians(45.f), 1.0f, 0.1f, 1000.0f);
    //glm_tans = glm::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    //glm_tans = glm::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    glm_tans = glm::lookAt(glm::vec3(1.0, 2.0, 1.0), glm::vec3(0.5, 0.5, -1.5), glm::vec3(0.0, 1.0, 0.0));
    //glm::vec4 glm_res(2.0, 4.5, 11.5, 1.0);
    //Vernon::printVector(glm_tans * glm_res);
    Vernon::printMatrix(glm_tans);
	return 0;
}
