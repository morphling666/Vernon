#ifndef LIGHT_H
#define LIGHT_H

#include <eigen3/Eigen/Eigen>

class Light {
public:
    Light() {
        intensity = Eigen::Vector3f::Zero();
        position = Eigen::Vector3f::Zero();
    }
    Light(Eigen::Vector3f &inten, Eigen::Vector3f &pos) {
        intensity = inten;
        position = pos;
    }
    Light(const Light &l) {
        intensity = l.intensity;
        position = l.position;
    }
    Eigen::Vector3f intensity;
    Eigen::Vector3f position;
};

#endif
