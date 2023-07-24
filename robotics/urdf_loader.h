#pragma once
#ifndef URDF_LOADER_H
#define URDF_LOADER_H

#include "physical_engine/kinematic/joint.h"
#include "tinyxml2.h"

#include <eigen3/Eigen/Eigen>
#include <string>

namespace Vernon {
namespace Robotics {

class Robot;

struct URDFMaterial {
    std::string name;
    union {
        Eigen::Vector4d rgba;
        std::string texture_path;
    } value;
};

struct URDFLink {
    std::string name;
};

enum URDFJointType { REVOLUTE_JOINT, CONTINUIOUS_JOINT, PRISMATRIC_JOINT, FIXED_JOINT, FLOATING_JOINT, PLANAR_JOINT };

struct URDFJoint {
    std::string name;
    std::string parent_name;
    std::string child_name;
    URDFJointType type;
};

class URDFLoader {
public:
    URDFLoader(const std::string &filename_);
    void operator>>(Robot &obj);
    void operator<<(Robot &obj);

private:
    void linkParser(tinyxml2::XMLElement *link_elem);
    void jointParser(tinyxml2::XMLElement *joint_elem);
    void transmissionParser(tinyxml2::XMLElement *transmission_elem);
    void frameParser(tinyxml2::XMLElement *frame_elem);

    void visualParser(tinyxml2::XMLElement *visual_elem);
    void collisionParser(tinyxml2::XMLElement *collision_elem);
    void inertialParser(tinyxml2::XMLElement *inertial_elem);
    void geometryParser(tinyxml2::XMLElement *geometry_elem);
    void materialParser(tinyxml2::XMLElement *material_elem);
    void originParser(tinyxml2::XMLElement *origin_elem);
    void colorParser(tinyxml2::XMLElement *color_elem);
    void textureParser(tinyxml2::XMLElement *texture_elem);
    // joint elem
    void parentParser(tinyxml2::XMLElement *parent_elem);
    void childParser(tinyxml2::XMLElement *child_elem);
    void axisParser(tinyxml2::XMLElement *axis_elem);
    void calibrationParser(tinyxml2::XMLElement *calibration_elem);
    void dynamicsParser(tinyxml2::XMLElement *dynamics_elem);
    void limitParser(tinyxml2::XMLElement *limit_elem);
    void mimicParser(tinyxml2::XMLElement *mimic_elem);
    void safetyControllerParser(tinyxml2::XMLElement *safety_elem);
    // transmition elem
    void transmissionJointParser(tinyxml2::XMLElement *joint_elem);
    void actuatorParser(tinyxml2::XMLElement *actuator_elem);
    std::string urdf_path;
};

} // namespace Robotics
} // namespace Vernon

#endif
