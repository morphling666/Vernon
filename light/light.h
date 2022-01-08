#ifndef LIGHT_H
#define LIGHT_H

#include <eigen3/Eigen/Eigen>

class Light{
public:
	Light(){
        color = Eigen::Vector3f::Zero();
        position = Eigen::Vector3f::Zero();
    }
private:
	Eigen::Vector3f color;
	Eigen::Vector3f position;
};


#endif
