#ifndef MATERIAL_H
#define MATERIAL_H

#include "physical_engine/physical_element.h"
#include <eigen3/Eigen/Eigen>

class Material {
public:
    Material() {}
    Material(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse,
             Eigen::Vector3f &specular) {
        ka = ambient;
        kd = diffuse;
        ks = specular;
    }
    Eigen::Vector3f ka;
    Eigen::Vector3f kd;
    Eigen::Vector3f ks;
    PhysicalElement *sim_elem;
};

#endif
