#include "robot.h"
#include "utils/string_utils.h"
#include <iostream>

namespace Vernon {
namespace Robotics {

URDFLoader::URDFLoader(const std::string &filename_) { urdf_path = filename_; }

void URDFLoader::operator>>(Robot &obj) {
    tinyxml2::XMLDocument doc;
    doc.LoadFile(urdf_path.c_str());
    tinyxml2::XMLElement *root_elem = doc.RootElement();
    if (root_elem) {
        std::cout << "robot name=" << root_elem->Name() << std::endl;
        // parser robot
        tinyxml2::XMLNode *inertial_node = root_elem->FirstChild();
        while (inertial_node) {
            std::string in_type(inertial_node->Value());
            tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
            if (in_type == "link")
                linkParser(inertial_elem);
            else if (in_type == "joint")
                jointParser(inertial_elem);
            else if (in_type == "transmission")
                transmissionParser(inertial_elem);
            else if (in_type == "frame")
                frameParser(inertial_elem);
            else if (in_type == "material")
                materialParser(inertial_elem);
            inertial_node = inertial_node->NextSibling();
        }
    }
}

void URDFLoader::operator<<(Robot &obj) {}

void URDFLoader::linkParser(tinyxml2::XMLElement *link_elem) {
    if (!link_elem)
        return;
    /* tinyxml2::XMLNode *inertial_node = link_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "inertial")
            inertialParser(inertial_elem);
        else if (in_type == "visual")
            visualParser(inertial_elem);
        else if (in_type == "collision")
            collisionParser(inertial_elem);
    }*/
    std::string name(link_elem->Attribute("name"));
    std::cout << "link name=" << name << std::endl;
    inertialParser(link_elem->FirstChildElement("inertial"));
    visualParser(link_elem->FirstChildElement("visual"));
    collisionParser(link_elem->FirstChildElement("collision"));
}

void URDFLoader::jointParser(tinyxml2::XMLElement *joint_elem) {
    if (!joint_elem)
        return;
    std::string name(joint_elem->Attribute("name"));
    std::cout << "joint name=" << name << std::endl;
    std::string type(joint_elem->Attribute("type"));
    std::cout << "joint type=" << type << std::endl;
    originParser(joint_elem->FirstChildElement("origin"));
    parentParser(joint_elem->FirstChildElement("parent"));
    childParser(joint_elem->FirstChildElement("child"));
    axisParser(joint_elem->FirstChildElement("axis"));
    calibrationParser(joint_elem->FirstChildElement("calibration"));
    dynamicsParser(joint_elem->FirstChildElement("dynamics"));
    limitParser(joint_elem->FirstChildElement("limit"));
    mimicParser(joint_elem->FirstChildElement("mimic"));
    safetyControllerParser(joint_elem->FirstChildElement("safety_controller"));
}

void URDFLoader::transmissionParser(tinyxml2::XMLElement *transmission_elem) {
    if (!transmission_elem)
        return;
    std::string type(transmission_elem->Attribute("type"));
    std::cout << "transmition type=" << type << std::endl;
    std::string name(transmission_elem->Attribute("name"));
    std::cout << "transmition name=" << name << std::endl;
    tinyxml2::XMLNode *inertial_node = transmission_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "joint")
            transmissionJointParser(inertial_elem);
        else if (in_type == "actuator")
            actuatorParser(inertial_elem);
        else if (in_type == "mechanicalReduction") {
            double mechanical_reduction = std::stod(inertial_elem->GetText());
            std::cout << "mechanical_reduction=" << mechanical_reduction << std::endl;
        }
        inertial_node = inertial_node->NextSibling();
    }
}

void URDFLoader::frameParser(tinyxml2::XMLElement *frame_elem) {
    if (!frame_elem)
        return;
}

void URDFLoader::visualParser(tinyxml2::XMLElement *visual_elem) {
    if (!visual_elem)
        return;
    if (visual_elem->Attribute("name")) {
        std::string name(visual_elem->Attribute("name"));
        std::cout << "visual name=" << name << std::endl;
    }
    originParser(visual_elem->FirstChildElement("origin"));
    geometryParser(visual_elem->FirstChildElement("geometry"));
    materialParser(visual_elem->FirstChildElement("material"));
}

void URDFLoader::collisionParser(tinyxml2::XMLElement *collision_elem) {
    if (!collision_elem)
        return;
    if (collision_elem->Attribute("name")) {
        std::string name(collision_elem->Attribute("name"));
        std::cout << "collision name=" << name << std::endl;
    }
    originParser(collision_elem->FirstChildElement("origin"));
    geometryParser(collision_elem->FirstChildElement("geometry"));
}

void URDFLoader::inertialParser(tinyxml2::XMLElement *inertial_elem) {
    if (!inertial_elem)
        return;
    tinyxml2::XMLNode *inertial_node = inertial_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "mass") {
            double mass = std::stod(inertial_elem->Attribute("value"));
            std::cout << "mass=" << mass << std::endl;
        } else if (in_type == "origin") {
            originParser(inertial_elem);
        } else if (in_type == "inertia") {
            Eigen::Matrix3d inert_mat;
            inert_mat.setZero();
            if (inertial_elem->Attribute("ixx")) {
                inert_mat(0, 0) = std::stod(inertial_elem->Attribute("ixx"));
            } else if (inertial_elem->Attribute("ixy")) {
                inert_mat(0, 1) = inert_mat(1, 0) = std::stod(inertial_elem->Attribute("ixy"));
            } else if (inertial_elem->Attribute("ixz")) {
                inert_mat(0, 2) = inert_mat(2, 0) = std::stod(inertial_elem->Attribute("ixz"));
            } else if (inertial_elem->Attribute("iyy")) {
                inert_mat(1, 1) = std::stod(inertial_elem->Attribute("iyy"));
            } else if (inertial_elem->Attribute("iyz")) {
                inert_mat(1, 2) = inert_mat(2, 1) = std::stod(inertial_elem->Attribute("iyz"));
            } else if (inertial_elem->Attribute("izz")) {
                inert_mat(2, 2) = std::stod(inertial_elem->Attribute("izz"));
            }
            std::cout << "inertia=" << inert_mat << std::endl;
        }
        inertial_node = inertial_node->NextSibling();
    }
}

void URDFLoader::geometryParser(tinyxml2::XMLElement *geometry_elem) {
    if (!geometry_elem)
        return;
    tinyxml2::XMLNode *geo = geometry_elem->FirstChild();
    while (geo) {
        std::string geo_type(geo->Value());
        if (geo_type == "box") {
            std::vector<std::string> box_size_list =
                Vernon::Utils::splitString(geo->ToElement()->Attribute("size"), " ");
            Eigen::Vector3d box_size(std::stod(box_size_list[0]), std::stod(box_size_list[1]),
                                     std::stod(box_size_list[2]));
            std::cout << "box size=" << box_size << std::endl;
        } else if (geo_type == "cylinder") {
            double length = std::stod(geo->ToElement()->Attribute("length"));
            double radius = std::stod(geo->ToElement()->Attribute("radius"));
            std::cout << "cylinder length=" << length << std::endl;
            std::cout << "cylinder radius=" << radius << std::endl;
        } else if (geo_type == "sphere") {
            double radius = std::stod(geo->ToElement()->Attribute("radius"));
            std::cout << "sphere radius=" << radius << std::endl;
        } else if (geo_type == "mesh") {
            std::string path(geo->ToElement()->Attribute("filename"));
            std::string scale(geo->ToElement()->Attribute("scale"));
            std::cout << "mesh path=" << path << std::endl;
        }
        geo = geo->NextSibling();
    }
}

void URDFLoader::originParser(tinyxml2::XMLElement *origin_elem) {
    if (!origin_elem)
        return;
    Eigen::Vector3d xyz(0.0, 0.0, 0.0);
    Eigen::Vector3d rpy(0.0, 0.0, 0.0);
    if (origin_elem->Attribute("xyz")) {
        std::vector<std::string> xyz_list = Vernon::Utils::splitString(origin_elem->Attribute("xyz"), " ");
        xyz = Eigen::Vector3d(std::stod(xyz_list[0]), std::stod(xyz_list[1]), std::stod(xyz_list[2]));
    }
    if (origin_elem->Attribute("rpy")) {
        std::vector<std::string> rpy_list = Vernon::Utils::splitString(origin_elem->Attribute("rpy"), " ");
        rpy = Eigen::Vector3d(std::stod(rpy_list[0]), std::stod(rpy_list[1]), std::stod(rpy_list[2]));
    }
    std::cout << "xyz=" << xyz << ", rpy=" << rpy << std::endl;
}

void URDFLoader::materialParser(tinyxml2::XMLElement *material_elem) {
    if (!material_elem)
        return;
    std::string name(material_elem->Attribute("name"));
    std::cout << "material name=" << name << std::endl;
    colorParser(material_elem->FirstChildElement("color"));
    textureParser(material_elem->FirstChildElement("texture"));
}

void URDFLoader::colorParser(tinyxml2::XMLElement *color_elem) {
    if (!color_elem)
        return;
    Eigen::Vector4d rgba(0.0, 0.0, 0.0, 1.0);
    if (color_elem->Attribute("rgba")) {
        std::vector<std::string> rgba_list = Vernon::Utils::splitString(color_elem->Attribute("rgba"), " ");
        rgba = Eigen::Vector4d(std::stod(rgba_list[0]), std::stod(rgba_list[1]), std::stod(rgba_list[2]),
                               std::stod(rgba_list[3]));
        std::cout << "color=" << rgba << std::endl;
    }
}

void URDFLoader::textureParser(tinyxml2::XMLElement *texture_elem) {
    if (!texture_elem)
        return;
    std::string filename(texture_elem->Attribute("filename"));
    std::cout << "texture filename=" << filename << std::endl;
}

void URDFLoader::parentParser(tinyxml2::XMLElement *parent_elem) {
    if (!parent_elem)
        return;
    std::string link_name(parent_elem->Attribute("link"));
    std::cout << "parent link=" << link_name << std::endl;
}

void URDFLoader::childParser(tinyxml2::XMLElement *child_elem) {
    if (!child_elem)
        return;
    std::string link_name(child_elem->Attribute("link"));
    std::cout << "child link=" << link_name << std::endl;
}

void URDFLoader::axisParser(tinyxml2::XMLElement *axis_elem) {
    if (!axis_elem)
        return;
    Eigen::Vector3d axis(1.0, 0.0, 0.0);
    if (axis_elem->Attribute("xyz")) {
        std::vector<std::string> axis_list = Vernon::Utils::splitString(axis_elem->Attribute("xyz"), " ");
        axis = Eigen::Vector3d(std::stod(axis_list[0]), std::stod(axis_list[1]), std::stod(axis_list[2]));
    }
    std::cout << "axis=" << axis << std::endl;
}

void URDFLoader::calibrationParser(tinyxml2::XMLElement *calibration_elem) {
    if (!calibration_elem)
        return;
    std::string rising(calibration_elem->Attribute("rising"));
    std::string falling(calibration_elem->Attribute("falling"));
    std::cout << "rising=" << rising << ", falling=" << falling << std::endl;
}

void URDFLoader::dynamicsParser(tinyxml2::XMLElement *dynamics_elem) {
    if (!dynamics_elem)
        return;
    double dampling = 0.0;
    double friction = 0.0;
    if (dynamics_elem->Attribute("dampling")) {
        dampling = std::stod(dynamics_elem->Attribute("dampling"));
    }
    if (dynamics_elem->Attribute("friction")) {
        friction = std::stod(dynamics_elem->Attribute("friction"));
    }
    std::cout << "dampling=" << dampling << ", friction=" << friction << std::endl;
}

void URDFLoader::limitParser(tinyxml2::XMLElement *limit_elem) {
    if (!limit_elem)
        return;
    double lower = 0.0;
    double upper = 0.0;
    double effort = 0.0;
    double velocity = 0.0;
    if (limit_elem->Attribute("lower")) {
        lower = std::stod(limit_elem->Attribute("lower"));
    }
    if (limit_elem->Attribute("upper")) {
        upper = std::stod(limit_elem->Attribute("upper"));
    }
    if (limit_elem->Attribute("effort")) {
        effort = std::stod(limit_elem->Attribute("effort"));
    }
    if (limit_elem->Attribute("velocity")) {
        velocity = std::stod(limit_elem->Attribute("velocity"));
    }
    std::cout << "lower=" << lower << ", upper=" << upper << ", effort=" << effort << ", velocity=" << velocity
              << std::endl;
}

void URDFLoader::mimicParser(tinyxml2::XMLElement *mimic_elem) {
    if (!mimic_elem)
        return;
    double multiplier = 0.0;
    double offset = 0.0;
    if (mimic_elem->Attribute("multiplier")) {
        multiplier = std::stod(mimic_elem->Attribute("multiplier"));
    }
    if (mimic_elem->Attribute("offset")) {
        offset = std::stod(mimic_elem->Attribute("offset"));
    }
    std::string joint(mimic_elem->Attribute("joint"));
    std::cout << "joint=" << joint << ", multiplier=" << multiplier << ", offset=" << offset << std::endl;
}

void URDFLoader::safetyControllerParser(tinyxml2::XMLElement *safety_elem) {
    if (!safety_elem)
        return;
    double soft_lower_limit = 0.0;
    double soft_upper_limit = 0.0;
    double k_position = 0.0;
    double k_velocity = 0.0;
    if (safety_elem->Attribute("soft_lower_limit")) {
        soft_lower_limit = std::stod(safety_elem->Attribute("soft_lower_limit"));
    }
    if (safety_elem->Attribute("soft_upper_limit")) {
        soft_upper_limit = std::stod(safety_elem->Attribute("soft_upper_limit"));
    }
    if (safety_elem->Attribute("k_position")) {
        k_position = std::stod(safety_elem->Attribute("k_position"));
    }
    if (safety_elem->Attribute("k_velocity")) {
        k_velocity = std::stod(safety_elem->Attribute("k_velocity"));
    }
    std::cout << "soft_lower_limit=" << soft_lower_limit << ", soft_upper_limit=" << soft_upper_limit
              << ", k_position=" << k_position << ", k_velocity=" << k_velocity << std::endl;
}

void URDFLoader::transmissionJointParser(tinyxml2::XMLElement *joint_elem) {
    if (!joint_elem)
        return;
    std::string name(joint_elem->Attribute("name"));
    std::cout << "joint name=" << name << std::endl;
    tinyxml2::XMLNode *inertial_node = joint_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "hardwareInterface") {
            std::cout << "hardwareInterface" << std::endl;
        }
        inertial_node = inertial_node->NextSibling();
    }
}
void URDFLoader::actuatorParser(tinyxml2::XMLElement *actuator_elem) {
    if (!actuator_elem)
        return;
    std::string name(actuator_elem->Attribute("name"));
    std::cout << "actuator name=" << name << std::endl;
    tinyxml2::XMLNode *inertial_node = actuator_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "mechanicalReduction") {
            double mechanical_reduction = 0;
            mechanical_reduction = std::stod(inertial_elem->Attribute("mechanicalReduction"));
            std::cout << "mechanical_reduction=" << mechanical_reduction << std::endl;
        } else if (in_type == "hardwareInterface")
            std::cout << "hardwareInterface" << std::endl;
        inertial_node = inertial_node->NextSibling();
    }
}

} // namespace Robotics
} // namespace Vernon
