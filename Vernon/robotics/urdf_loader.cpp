#include "urdf_loader.h"
#include "asset/asset_service.h"
#include "geometry/surface_mesh/box_mesh.h"
#include "geometry/surface_mesh/capsule_mesh.h"
#include "geometry/surface_mesh/cylinder_mesh.h"
#include "geometry/surface_mesh/sphere_mesh.h"
#include "render/texture/asset/texture_asset_provider.h"
#include "robot.h"
#include "scene/importer.h"
// #include "scene/object_loader.h"
#include "utils/common.hpp"
#include "utils/format.hpp"
#include <iostream>

namespace vernon {
namespace robotics {

URDFLoader::URDFLoader(std::filesystem::path file_path, RobotBaseType flag)
    : path_(std::move(file_path)), base_type_(flag) {
    urdfParser();
}

void URDFLoader::urdfParser() {
    tinyxml2::XMLDocument doc;
    doc.LoadFile(path_.string().c_str());
    tinyxml2::XMLElement *root_elem = doc.RootElement();
    if (root_elem) {
        name_ = root_elem->Attribute("name");
        std::cout << "robot name=" << name_ << std::endl;
        // parser robot
        tinyxml2::XMLNode *inertial_node = root_elem->FirstChild();
        while (inertial_node) {
            std::string in_type(inertial_node->Value());
            tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
            if (in_type == "link") {
                URDFLink link = linkParser(inertial_elem);
                links_[link.name] = link;
            } else if (in_type == "joint") {
                URDFJoint joint = jointParser(inertial_elem);
                joints_[joint.name] = joint;
            } else if (in_type == "transmission") {
                URDFTransmission transmission = transmissionParser(inertial_elem);
                transmissions_[transmission.name] = transmission;
            } else if (in_type == "frame") {
                URDFFrame frame = frameParser(inertial_elem);
                frames_[frame.name] = frame;
            } else if (in_type == "material") {
                URDFMaterial material = materialParser(inertial_elem);
                materials_[material.name] = material;
            }
            inertial_node = inertial_node->NextSibling();
        }
    }
}

void URDFLoader::operator>>(Robot &robot) {
    robot.name() = name_;
    std::unordered_map<std::string, render::MaterialCOW> materials;
    for (auto it = links_.begin(); it != links_.end(); ++it) {
        std::cout << "name=" << it->first << std::endl;
        auto link = std::make_shared<physics::kinematics::Link>(it->first);
        link->setMass(it->second.inertial.mass);
        link->setInertia(it->second.inertial.inertia);
        link->setRelativeFrame(it->second.inertial.origin.xyz,
                               utils::getRotationFromEuler(it->second.inertial.origin.rpy));

        int index = 0;
        for (auto &visual : it->second.visual) {
            std::string &geo_type = visual.geometry.geo_type;
            std::string geo_name;
            if (!visual.name.has_value()) {
                geo_name = utils::format("{}_{}", link->name(), index);
            } else {
                geo_name = visual.name.value();
            }

            render::MaterialCOW material;
            if (materials.count(visual.material.name)) {
                material = materials[visual.material.name];
            } else {
                material = utils::makeCopyOnWrite<render::BlinnPhongMaterial>();
                auto *mat = dynamic_cast<render::BlinnPhongMaterial *>(material.sharedWrite());
                mat->setName(visual.material.name);
                if (visual.material.rgba.has_value()) {
                    Eigen::Vector4f rgba = visual.material.rgba.value();
                    // URDF rgba.w is opacity (1 = opaque). BlinnPhongMaterial::d_ is the same.
                    mat->setTransparency(rgba(3));
                    std::cout << "color=" << rgba << std::endl;
                    mat->setDiffuseColor(Eigen::Vector3f(rgba(0), rgba(1), rgba(2)));
                } else if (visual.material.texture_path.has_value()) {
                    auto provider = asset::AssetService::provider<render::Texture2DProvider>();
                    if (!provider) {
                        VERNON_PANIC("Failed to query Texture2DProvider: {}", provider.unwrap_err());
                    }
                    auto loaded = provider.unwrap().get().import(visual.material.texture_path.value(), {},
                                                                 {render::TextureContent::Color, true});
                    if (!loaded) {
                        VERNON_PANIC("Failed to import URDF Texture2D: {}", loaded.unwrap_err());
                    }
                    mat->setDiffuseMap(*std::move(loaded).unwrap());
                }
                materials[visual.material.name] = material;
            }

            std::cout << "geo type=" << geo_type << std::endl;
            if (geo_type == "box") {
                BoxMeshCreator creator(visual.geometry.box_size.value());
                auto *comp = link->addGeometryComponent<DeformableMeshComponent>(std::move(geo_name));
                auto box = std::make_shared<geometry::DeformableMesh>();
                creator.build(box.get());
                comp->setMesh(box);
                comp->setRelativeFrame(visual.origin.xyz, utils::getRotationFromEuler(visual.origin.rpy));
                comp->setMaterial(material);
            } else if (geo_type == "cylinder") {
                Eigen::Vector2f size = visual.geometry.cylinder_size.value();
                CylinderMeshCreator creator(size.x(), size.y());
                auto *comp = link->addGeometryComponent<DeformableMeshComponent>(std::move(geo_name));
                auto cylinder = std::make_shared<geometry::DeformableMesh>();
                creator.build(cylinder.get());
                comp->setMesh(cylinder);
                comp->setRelativeFrame(visual.origin.xyz, utils::getRotationFromEuler(visual.origin.rpy));
                comp->rotateInRefFrame(M_PI / 2, Eigen::Vector3f(1.0, 0.0, 0.0), utils::Frame3f{},
                                       utils::Transform3f::ImplUpdate);
                comp->setMaterial(material);
            } else if (geo_type == "sphere") {
                SphereMeshCreator creator(visual.geometry.sphere_radius.value());
                auto *comp = link->addGeometryComponent<DeformableMeshComponent>(std::move(geo_name));
                auto sphere = std::make_shared<geometry::DeformableMesh>();
                creator.build(sphere.get());
                comp->setMesh(sphere);
                comp->setRelativeFrame(visual.origin.xyz, utils::getRotationFromEuler(visual.origin.rpy));
                comp->setMaterial(material);
            } else if (geo_type == "mesh") {
                int pos;
                std::filesystem::path path = visual.geometry.mesh_info.value().first;
                if (path_.has_parent_path()) {
                    path = path_.parent_path().append(path.string());
                }
                Importer importer(path);
                std::vector<std::shared_ptr<Object>> objects(1, link);
                importer >> objects;
                link->geometries().visit([&visual, &geo_name, &material](auto &&comp) {
                    comp->scaleInRefFrame(visual.geometry.mesh_info.value().second, utils::Frame3f{},
                                          utils::Transform3f::ImplUpdate);
                    comp->setRelativeFrame(visual.origin.xyz, utils::getRotationFromEuler(visual.origin.rpy));
                    comp->name() = geo_name;
                    comp->setMaterial(material);
                });
                // ObjectLoader loader(path);
                // for (auto &comp : loader >> *link) {
                //     comp->scaleInRefFrame(visual.geometry.mesh_info.value().second, utils::Frame3f{},
                //                           utils::Transform3f::ImplUpdate);
                //     comp->setRelativeFrame(visual.origin.xyz, utils::getRotationFromEuler(visual.origin.rpy));
                //     comp->name() = geo_name;
                //     comp->setMaterial(material);
                // }
            } else if (geo_type == "capsule") {
                Eigen::Vector2f size = visual.geometry.capsule_size.value();
                CapsuleMeshCreator creator(size.x(), size.y());
                auto *comp = link->addGeometryComponent<DeformableMeshComponent>(std::move(geo_name));
                auto capsule = std::make_shared<geometry::DeformableMesh>();
                creator.build(capsule.get());
                comp->setMesh(capsule);
                comp->setRelativeFrame(visual.origin.xyz, utils::getRotationFromEuler(visual.origin.rpy));
                comp->rotateInRefFrame(M_PI / 2, Eigen::Vector3f(1.0, 0.0, 0.0), utils::Frame3f{},
                                       utils::Transform3f::ImplUpdate);
                comp->setMaterial(material);
            }
            index++;
        }
        index = 0;
        std::cout << "collider size=" << it->second.collision.size() << std::endl;
        for (auto &collider : it->second.collision) {
            std::string &geo_type = collider.geometry.geo_type;
            std::string geo_name;
            if (!collider.name.has_value()) {
                geo_name = utils::format("{}_collider_{}", link->name(), index);
            } else {
                geo_name = collider.name.value();
            }
            std::cout << "collider name=" << geo_name << std::endl;
            std::cout << "geo type=" << geo_type << std::endl;
            if (geo_type == "box") {
                auto box = std::make_shared<BoxCollider3f>(collider.geometry.box_size.value());
                auto *comp = link->addColliderComponent<BoxColliderComponent<float, 3>>(std::move(geo_name));
                comp->setCollider(box);
                comp->setRelativeFrame(collider.origin.xyz, utils::getRotationFromEuler<float>(collider.origin.rpy));
            } else if (geo_type == "cylinder") {
                /// TODO: use true cylinder collider, temporarily use capsule as a hack
                Eigen::Vector2f size = collider.geometry.cylinder_size.value();
                // // auto cylinder = link->addCollider<geometry::CylinderColliderf>(size.x(), size.y());
                // auto cylinder = link->addColliderComponent<geometry::BoxCollider3f>(
                //     Eigen::Vector3f{2 * size.y(), 2 * size.y(), size.x()});
                // cylinder->setRelativeFrame(collider.origin.xyz, utils::getRotationFromEuler(collider.origin.rpy));
                // cylinder->name() = geo_name;
                auto cylinder = std::make_shared<CapsuleCollider3f>(size.x(), size.y());
                auto *comp = link->addColliderComponent<CapsuleColliderComponent<float, 3>>(std::move(geo_name));
                comp->setCollider(cylinder);
                comp->setRelativeFrame(collider.origin.xyz, utils::getRotationFromEuler(collider.origin.rpy));
                comp->rotateInRefFrame(M_PI / 2, Eigen::Vector3f(1.0, 0.0, 0.0), utils::Frame3f{},
                                       utils::Transform3f::ImplUpdate);

            } else if (geo_type == "sphere") {
                auto sphere = std::make_shared<SphereCollider3f>(collider.geometry.sphere_radius.value());
                auto *comp = link->addColliderComponent<SphereColliderComponent<float, 3>>(std::move(geo_name));
                comp->setCollider(sphere);
                comp->setRelativeFrame(collider.origin.xyz, utils::getRotationFromEuler<float>(collider.origin.rpy));
            } else if (geo_type == "mesh") {
                /// TODO: (xinyuy) use convexhull which decompose mesh
                // int pos;
                // std::string path = collider.geometry.mesh_info.value().first;
                // if ((pos = urdf_path.find_last_of('/')) != std::string::npos) {
                //     path = urdf_path.substr(0, pos) + '/' + path;
                // }
                // std::cout << "path=" << path << std::endl;
                // std::shared_ptr<geometry::PolygonMesh> mesh = std::make_shared<geometry::PolygonMesh>(path);
                // mesh->scale(collider.geometry.mesh_info.value().second);
                // mesh->frame().setLocalCoordinate(collider.origin.xyz,
                // utils::getRotationFromEuler(collider.origin.rpy)); mesh->name() = geo_name;
            } else if (geo_type == "capsule") {
                Eigen::Vector2f size = collider.geometry.capsule_size.value();
                /// TODO: support length, radius constructor
                auto capsule = std::make_shared<CapsuleCollider3f>(size.x(), size.y());
                auto *comp = link->addColliderComponent<CapsuleColliderComponent<float, 3>>(std::move(geo_name));
                comp->setCollider(capsule);
                comp->setRelativeFrame(collider.origin.xyz, utils::getRotationFromEuler(collider.origin.rpy));
                comp->rotateInRefFrame(M_PI / 2, Eigen::Vector3f(1.0, 0.0, 0.0), utils::Frame3f{},
                                       utils::Transform3f::ImplUpdate);
            }
            index++;
        }
        robot.addLink(link);
    }
    for (auto it = joints_.begin(); it != joints_.end(); ++it) {
        std::shared_ptr<physics::kinematics::Joint> joint;
        if (it->second.type == "fixed") {
            joint = std::make_shared<physics::kinematics::FixedJoint>(it->first);
        } else if (it->second.type == "continuous") {
            auto cj = std::make_shared<physics::kinematics::ContinousJoint>(it->first, it->second.axis.value());
            joint = cj;
        } else if (it->second.type == "revolute") {
            auto rj = std::make_shared<physics::kinematics::RevoluteJoint>(it->first, it->second.axis.value());
            if (it->second.limit) {
                rj->limit().lower = it->second.limit->lower;
                rj->limit().upper = it->second.limit->upper;
                rj->limit().effort = it->second.limit->effort;
                rj->limit().velocity = it->second.limit->velocity;
            }
            if (it->second.dynamics) {
                rj->friction() = it->second.dynamics->friction;
            }
            joint = rj;
        } else if (it->second.type == "prismatic") {
            auto pj = std::make_shared<physics::kinematics::PrismaticJoint>(it->first, it->second.axis.value());
            if (it->second.limit) {
                pj->limit().lower = it->second.limit->lower;
                pj->limit().upper = it->second.limit->upper;
                pj->limit().effort = it->second.limit->effort;
                pj->limit().velocity = it->second.limit->velocity;
            }
            if (it->second.dynamics) {
                pj->damping() = it->second.dynamics->damping;
            }
            joint = pj;
        } else if (it->second.type == "floating") {
            joint = std::make_shared<physics::kinematics::FloatingJoint>(it->first);
        } else if (it->second.type == "planar") {
            joint = std::make_shared<physics::kinematics::PlanarJoint>(it->first, it->second.axis.value());
        }
        joint->setRelativeFrame(it->second.origin.xyz, utils::getRotationFromEuler(it->second.origin.rpy));
        joint->setChildParentLink(it->second.child_name, it->second.parent_name);
        robot.addJoint(joint);
    }
    // transmission
    // for (auto &transmission : transmissions_) {
    //     std::shared_ptr<physics::kinematics::Actuator> actuator;
    //     robot.addActuator(actuator);
    // }
    // frame
    for (auto &frame : frames_) {
        robot.addReferenceFrame(ReferenceFrame{frame.first, frame.second.link, frame.second.xyz});
    }
    robot.build();
}

URDFLink URDFLoader::linkParser(tinyxml2::XMLElement *link_elem) {
    URDFLink link;
    if (!link_elem)
        return link;
    std::string name(link_elem->Attribute("name"));
    std::cout << "link name=" << name << std::endl;
    link.name = name;
    tinyxml2::XMLNode *inertial_node = link_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        std::cout << "link intype=" << in_type << std::endl;
        if (in_type == "inertial") {
            link.inertial = inertialParser(inertial_elem);
        } else if (in_type == "visual") {
            link.visual.emplace_back(visualParser(inertial_elem));
        } else if (in_type == "collision") {
            link.collision.emplace_back(collisionParser(inertial_elem));
        }
        inertial_node = inertial_node->NextSibling();
    }
    return link;
}

URDFJoint URDFLoader::jointParser(tinyxml2::XMLElement *joint_elem) {
    URDFJoint joint;
    if (!joint_elem)
        return joint;
    std::string name(joint_elem->Attribute("name"));
    joint.name = name;
    std::cout << "joint name=" << name << std::endl;
    std::string type(joint_elem->Attribute("type"));
    joint.type = type;
    std::cout << "joint type=" << type << std::endl;
    joint.origin = originParser(joint_elem->FirstChildElement("origin"));
    joint.parent_name = parentParser(joint_elem->FirstChildElement("parent"));
    joint.child_name = childParser(joint_elem->FirstChildElement("child"));
    joint.axis = axisParser(joint_elem->FirstChildElement("axis"));
    calibrationParser(joint_elem->FirstChildElement("calibration"));
    joint.dynamics = dynamicsParser(joint_elem->FirstChildElement("dynamics"));
    joint.limit = limitParser(joint_elem->FirstChildElement("limit"));
    mimicParser(joint_elem->FirstChildElement("mimic"));
    joint.safety_controller = safetyControllerParser(joint_elem->FirstChildElement("safety_controller"));
    return joint;
}

URDFTransmission URDFLoader::transmissionParser(tinyxml2::XMLElement *transmission_elem) {
    URDFTransmission transmission;
    if (!transmission_elem)
        return transmission;
    if (transmission_elem->Attribute("type")) {
        transmission.type = transmission_elem->Attribute("type");
        std::cout << "transmition type=" << transmission.type << std::endl;
    }
    if (transmission_elem->Attribute("name")) {
        transmission.name = transmission_elem->Attribute("name");
        std::cout << "transmition name=" << transmission.name << std::endl;
    }
    tinyxml2::XMLNode *inertial_node = transmission_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "joint")
            transmission.joints.emplace_back(transmissionJointParser(inertial_elem));
        else if (in_type == "actuator")
            transmission.actuators.emplace_back(actuatorParser(inertial_elem));
        else if (in_type == "mechanicalReduction") {
            transmission.mechanical_reduction = std::stod(inertial_elem->GetText());
            std::cout << "mechanical_reduction=" << transmission.mechanical_reduction << std::endl;
        }
        inertial_node = inertial_node->NextSibling();
    }
    return transmission;
}

URDFFrame URDFLoader::frameParser(tinyxml2::XMLElement *frame_elem) {
    URDFFrame frame;
    if (!frame_elem)
        return frame;
    if (frame_elem->Attribute("name")) {
        std::string name(frame_elem->Attribute("name"));
        frame.name = name;
    }
    if (frame_elem->Attribute("link")) {
        std::string link(frame_elem->Attribute("link"));
        frame.link = link;
    }
    if (frame_elem->Attribute("xyz")) {
        std::string xyz_str(frame_elem->Attribute("xyz"));
        std::vector<ConstView<std::string>> xyz_list = split<std::string>(xyz_str, " ");
        frame.xyz = Eigen::Vector3d(std::stod(xyz_list[0].toValue()), std::stod(xyz_list[1].toValue()),
                                    std::stod(xyz_list[2].toValue()));
    }
    return frame;
}

URDFVisual URDFLoader::visualParser(tinyxml2::XMLElement *visual_elem) {
    URDFVisual visual;
    if (!visual_elem)
        return visual;
    if (visual_elem->Attribute("name")) {
        std::string name(visual_elem->Attribute("name"));
        std::cout << "visual name=" << name << std::endl;
        visual.name = name;
    }
    visual.origin = originParser(visual_elem->FirstChildElement("origin"));
    visual.geometry = geometryParser(visual_elem->FirstChildElement("geometry"));
    visual.material = materialParser(visual_elem->FirstChildElement("material"));
    return visual;
}

URDFCollision URDFLoader::collisionParser(tinyxml2::XMLElement *collision_elem) {
    URDFCollision collision;
    if (!collision_elem)
        return collision;
    if (collision_elem->Attribute("name")) {
        std::string name(collision_elem->Attribute("name"));
        std::cout << "collision name=" << name << std::endl;
        collision.name = name;
    }
    collision.origin = originParser(collision_elem->FirstChildElement("origin"));
    collision.geometry = geometryParser(collision_elem->FirstChildElement("geometry"));
    return collision;
}

URDFInertial URDFLoader::inertialParser(tinyxml2::XMLElement *inertial_elem) {
    URDFInertial inertial;
    if (!inertial_elem)
        return inertial;
    tinyxml2::XMLNode *inertial_node = inertial_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "mass") {
            inertial.mass = std::stod(inertial_elem->Attribute("value"));
            std::cout << "mass=" << inertial.mass << std::endl;
        } else if (in_type == "origin") {
            inertial.origin = originParser(inertial_elem);
        } else if (in_type == "inertia") {
            if (inertial_elem->Attribute("ixx")) {
                inertial.inertia(0, 0) = std::stod(inertial_elem->Attribute("ixx"));
            }
            if (inertial_elem->Attribute("ixy")) {
                inertial.inertia(0, 1) = inertial.inertia(1, 0) = std::stod(inertial_elem->Attribute("ixy"));
            }
            if (inertial_elem->Attribute("ixz")) {
                inertial.inertia(0, 2) = inertial.inertia(2, 0) = std::stod(inertial_elem->Attribute("ixz"));
            }
            if (inertial_elem->Attribute("iyy")) {
                inertial.inertia(1, 1) = std::stod(inertial_elem->Attribute("iyy"));
            }
            if (inertial_elem->Attribute("iyz")) {
                inertial.inertia(1, 2) = inertial.inertia(2, 1) = std::stod(inertial_elem->Attribute("iyz"));
            }
            if (inertial_elem->Attribute("izz")) {
                inertial.inertia(2, 2) = std::stod(inertial_elem->Attribute("izz"));
            }
            std::cout << "inertia=" << inertial.inertia << std::endl;
        }
        inertial_node = inertial_node->NextSibling();
    }
    return inertial;
}

URDFGeometry URDFLoader::geometryParser(tinyxml2::XMLElement *geometry_elem) {
    URDFGeometry geometry;
    if (!geometry_elem)
        return geometry;
    tinyxml2::XMLNode *geo = geometry_elem->FirstChild();
    while (geo) {
        std::string geo_type(geo->Value());
        geometry.geo_type = geo_type;
        if (geo_type == "box") {
            std::string size_str(geo->ToElement()->Attribute("size"));
            std::vector<ConstView<std::string>> box_size_list = split<std::string>(size_str, " ");
            geometry.box_size =
                Eigen::Vector3f(std::stof(box_size_list[0].toValue()), std::stof(box_size_list[1].toValue()),
                                std::stof(box_size_list[2].toValue()));
            std::cout << "box size=" << geometry.box_size.value() << std::endl;
        } else if (geo_type == "cylinder") {
            double length = std::stof(geo->ToElement()->Attribute("length"));
            double radius = std::stof(geo->ToElement()->Attribute("radius"));
            geometry.cylinder_size = Eigen::Vector2f(length, radius);
            std::cout << "cylinder length=" << length << std::endl;
            std::cout << "cylinder radius=" << radius << std::endl;
        } else if (geo_type == "sphere") {
            geometry.sphere_radius = std::stof(geo->ToElement()->Attribute("radius"));
            std::cout << "sphere radius=" << geometry.sphere_radius.value() << std::endl;
        } else if (geo_type == "capsule") {
            double length = std::stof(geo->ToElement()->Attribute("length"));
            double radius = std::stof(geo->ToElement()->Attribute("radius"));
            geometry.capsule_size = Eigen::Vector2f(length, radius);
            std::cout << "capsule length=" << length << std::endl;
            std::cout << "capsule radius=" << radius << std::endl;
        } else if (geo_type == "mesh") {
            Eigen::Vector3f scale(1.0, 1.0, 1.0);
            if (geo->ToElement()->Attribute("scale")) {
                std::string scale_str(geo->ToElement()->Attribute("scale"));
                std::vector<ConstView<std::string>> scale_list = split<std::string>(scale_str, " ");
                scale = Eigen::Vector3f(std::stof(scale_list[0].toValue()), std::stof(scale_list[1].toValue()),
                                        std::stof(scale_list[2].toValue()));
            }
            geometry.mesh_info =
                std::pair<std::string, Eigen::Vector3f>{geo->ToElement()->Attribute("filename"), scale};
            std::cout << "mesh info=" << geometry.mesh_info.value().first << std::endl;
        }
        geo = geo->NextSibling();
    }
    return geometry;
}

URDFOrigin URDFLoader::originParser(tinyxml2::XMLElement *origin_elem) {
    URDFOrigin origin;
    if (!origin_elem)
        return origin;
    if (origin_elem->Attribute("xyz")) {
        std::string xyz_str(origin_elem->Attribute("xyz"));
        std::vector<ConstView<std::string>> xyz_list = split<std::string>(xyz_str, " ");
        origin.xyz = Eigen::Vector3f(std::stof(xyz_list[0].toValue()), std::stof(xyz_list[1].toValue()),
                                     std::stof(xyz_list[2].toValue()));
    }
    if (origin_elem->Attribute("rpy")) {
        std::string rpy_str(origin_elem->Attribute("rpy"));
        std::vector<ConstView<std::string>> rpy_list = split<std::string>(rpy_str, " ");
        origin.rpy = Eigen::Vector3f(std::stof(rpy_list[0].toValue()), std::stof(rpy_list[1].toValue()),
                                     std::stof(rpy_list[2].toValue()));
    }
    std::cout << "xyz=" << origin.xyz << ", rpy=" << origin.rpy << std::endl;
    return origin;
}

URDFMaterial URDFLoader::materialParser(tinyxml2::XMLElement *material_elem) {
    URDFMaterial material;
    if (!material_elem)
        return material;
    if (material_elem->Attribute("name")) {
        material.name = std::string(material_elem->Attribute("name"));
        std::cout << "material name=" << material.name << std::endl;
        if (materials_.find(material.name) != materials_.end())
            return materials_[material.name];
    }
    material.rgba = colorParser(material_elem->FirstChildElement("color"));
    material.texture_path = textureParser(material_elem->FirstChildElement("texture"));
    return material;
}

std::optional<Eigen::Vector4f> URDFLoader::colorParser(tinyxml2::XMLElement *color_elem) {
    if (!color_elem)
        return {};
    Eigen::Vector4f rgba(0.0, 0.0, 0.0, 1.0);
    if (color_elem->Attribute("rgba")) {
        std::string rgba_str(color_elem->Attribute("rgba"));
        std::vector<ConstView<std::string>> rgba_list = split<std::string>(rgba_str, " ");
        rgba = Eigen::Vector4f(std::stof(rgba_list[0].toValue()), std::stof(rgba_list[1].toValue()),
                               std::stof(rgba_list[2].toValue()), std::stof(rgba_list[3].toValue()));
        std::cout << "color=" << rgba << std::endl;
    }
    return rgba;
}

std::optional<std::string> URDFLoader::textureParser(tinyxml2::XMLElement *texture_elem) {
    if (!texture_elem)
        return {};
    std::string filename(texture_elem->Attribute("filename"));
    std::cout << "texture filename=" << filename << std::endl;
    return filename;
}

std::string URDFLoader::parentParser(tinyxml2::XMLElement *parent_elem) {
    if (!parent_elem)
        return "";
    std::string link_name(parent_elem->Attribute("link"));
    std::cout << "parent link=" << link_name << std::endl;
    return link_name;
}

std::string URDFLoader::childParser(tinyxml2::XMLElement *child_elem) {
    if (!child_elem)
        return "";
    std::string link_name(child_elem->Attribute("link"));
    std::cout << "child link=" << link_name << std::endl;
    return link_name;
}

std::optional<Eigen::Vector3f> URDFLoader::axisParser(tinyxml2::XMLElement *axis_elem) {
    if (!axis_elem)
        return {};
    Eigen::Vector3f axis(1.0, 0.0, 0.0);
    if (axis_elem->Attribute("xyz")) {
        std::string axis_str(axis_elem->Attribute("xyz"));
        std::vector<ConstView<std::string>> axis_list = split<std::string>(axis_str, " ");
        axis = Eigen::Vector3f(std::stof(axis_list[0].toValue()), std::stof(axis_list[1].toValue()),
                               std::stof(axis_list[2].toValue()));
    }
    std::cout << "axis=" << axis << std::endl;
    return axis;
}

void URDFLoader::calibrationParser(tinyxml2::XMLElement *calibration_elem) {
    if (!calibration_elem)
        return;
    std::string rising(calibration_elem->Attribute("rising"));
    std::string falling(calibration_elem->Attribute("falling"));
    std::cout << "rising=" << rising << ", falling=" << falling << std::endl;
}

std::optional<URDFJoint::Dynamics> URDFLoader::dynamicsParser(tinyxml2::XMLElement *dynamics_elem) {
    if (!dynamics_elem)
        return std::nullopt;
    URDFJoint::Dynamics dynamics;
    if (dynamics_elem->Attribute("dampling")) {
        dynamics.damping = std::stod(dynamics_elem->Attribute("dampling"));
    }
    if (dynamics_elem->Attribute("friction")) {
        dynamics.friction = std::stod(dynamics_elem->Attribute("friction"));
    }

    utils::println("damping={}, friction={}", dynamics.damping, dynamics.friction);
    return dynamics;
}

std::optional<URDFJoint::Limit> URDFLoader::limitParser(tinyxml2::XMLElement *limit_elem) {
    if (!limit_elem)
        return std::nullopt;
    URDFJoint::Limit limit;
    if (limit_elem->Attribute("lower")) {
        limit.lower = std::stod(limit_elem->Attribute("lower"));
    }
    if (limit_elem->Attribute("upper")) {
        limit.upper = std::stod(limit_elem->Attribute("upper"));
    }
    if (limit_elem->Attribute("effort")) {
        limit.effort = std::stod(limit_elem->Attribute("effort"));
    }
    if (limit_elem->Attribute("velocity")) {
        limit.velocity = std::stod(limit_elem->Attribute("velocity"));
    }
    utils::println("lower={}, upper={}, effort={}. velocity={}", limit.lower, limit.upper, limit.effort,
                   limit.velocity);
    return limit;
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

std::optional<URDFJoint::SafetyController> URDFLoader::safetyControllerParser(tinyxml2::XMLElement *safety_elem) {
    if (!safety_elem)
        return std::nullopt;
    double soft_lower_limit = 0.0;
    double soft_upper_limit = 0.0;
    double k_position = 0.0;
    double k_velocity = 0.0;
    URDFJoint::SafetyController safety_controller;
    if (safety_elem->Attribute("soft_lower_limit")) {
        safety_controller.soft_lower_limit = std::stod(safety_elem->Attribute("soft_lower_limit"));
    }
    if (safety_elem->Attribute("soft_upper_limit")) {
        safety_controller.soft_upper_limit = std::stod(safety_elem->Attribute("soft_upper_limit"));
    }
    if (safety_elem->Attribute("k_position")) {
        safety_controller.k_position = std::stod(safety_elem->Attribute("k_position"));
    }
    if (safety_elem->Attribute("k_velocity")) {
        safety_controller.k_velocity = std::stod(safety_elem->Attribute("k_velocity"));
    }
    utils::println("soft_lower_limit={}, soft_upper_limit={}, k_position={}. k_velocity={}",
                   safety_controller.soft_lower_limit, safety_controller.soft_upper_limit, safety_controller.k_position,
                   safety_controller.k_velocity);
    return safety_controller;
}

TransmissionJoint URDFLoader::transmissionJointParser(tinyxml2::XMLElement *joint_elem) {
    TransmissionJoint joint;
    if (!joint_elem)
        return joint;
    std::string name(joint_elem->Attribute("name"));
    std::cout << "joint name=" << name << std::endl;
    joint.name = name;
    tinyxml2::XMLNode *inertial_node = joint_elem->FirstChild();
    while (inertial_node) {
        std::string in_type(inertial_node->Value());
        tinyxml2::XMLElement *inertial_elem = inertial_node->ToElement();
        if (in_type == "hardwareInterface") {
            std::cout << "hardwareInterface" << std::endl;
        }
        inertial_node = inertial_node->NextSibling();
    }
    return joint;
}

TransmissionActuator URDFLoader::actuatorParser(tinyxml2::XMLElement *actuator_elem) {
    TransmissionActuator actuator;
    if (!actuator_elem)
        return actuator;
    std::string name(actuator_elem->Attribute("name"));
    std::cout << "actuator name=" << name << std::endl;
    actuator.name = name;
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
    return actuator;
}

} // namespace robotics
} // namespace vernon
