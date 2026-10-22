#include "urdf_loader.h"
#include "geometry/surface_mesh/shapes.h"
#include "logger/logger.h"
#include "physics_engine/articulation.h"
#include "physics_engine/physics_components.h"
#include "scene/imported_scene.h"
#include "scene/importer.h"
#include "scene/material_import.h"
#include "scene/mesh_build.h"
#include "scene/render_records.h"
#include "scene/transform_hierarchy.h"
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

namespace {

using physics::kinematics::JointPose;

Result<JointPose, std::string> originPose(const URDFOrigin &origin) {
    auto rotation = utils::Rotation<f64, 3>::fromRollPitchYaw(origin.rpy.cast<f64>());
    if (!rotation) {
        return Err(std::string("a URDF origin's rpy is not finite"));
    }
    auto pose = JointPose::from(std::move(rotation).unwrap(), origin.xyz.cast<f64>());
    if (!pose) {
        return Err(std::string("a URDF origin's xyz is not finite"));
    }
    return Ok(std::move(pose).unwrap());
}

/// The inertia about the center of mass along the link's axes, from the URDF's along the inertial origin's axes.
Result<physics::BodyInertia, std::string> linkInertia(const URDFInertial &inertial) {
    auto rotation = utils::Rotation<f64, 3>::fromRollPitchYaw(inertial.origin.rpy.cast<f64>());
    if (!rotation) {
        return Err(std::string("an inertial origin's rpy is not finite"));
    }
    const Eigen::Matrix3d &link_from_inertial = rotation.unwrap().matrix();
    return Ok(physics::BodyInertia{inertial.mass,
                                   link_from_inertial * inertial.inertia * link_from_inertial.transpose(),
                                   inertial.origin.xyz.cast<f64>()});
}

Result<physics::kinematics::JointParam, std::string> jointParam(const URDFJoint &joint) {
    using namespace physics::kinematics;
    const Eigen::Vector3f axis = joint.axis.value_or(Eigen::Vector3f::UnitX());
    JointLimit limit;
    if (joint.limit) {
        limit.lower = joint.limit->lower;
        limit.upper = joint.limit->upper;
        limit.effort = joint.limit->effort;
        limit.velocity = joint.limit->velocity;
    }
    const URDFJoint::Dynamics dynamics = joint.dynamics.value_or(URDFJoint::Dynamics{});
    if (joint.type == "fixed") {
        return Ok(JointParam(FixedJointParam{}));
    } else if (joint.type == "continuous") {
        return Ok(JointParam(ContinuousJointParam(axis)));
    } else if (joint.type == "revolute") {
        return Ok(JointParam(RevoluteJointParam(axis, limit, dynamics.friction)));
    } else if (joint.type == "prismatic") {
        return Ok(JointParam(PrismaticJointParam(axis, limit, dynamics.damping)));
    } else if (joint.type == "floating") {
        return Ok(JointParam(FloatingJointParam{}));
    } else if (joint.type == "planar") {
        return Ok(JointParam(PlanarJointParam(axis)));
    }
    return Err("joint " + joint.name + " has an unknown type " + joint.type);
}

/// A collider's shape in its own space; none for a shape colliders do not cover.
Option<physics::ColliderShape> colliderShape(const URDFGeometry &geometry) {
    if (geometry.geo_type == "box") {
        return physics::ColliderShape(geometry::Box3f(geometry.box_size.value()));
    } else if (geometry.geo_type == "sphere") {
        return physics::ColliderShape(geometry::Sphere3f(static_cast<f32>(geometry.sphere_radius.value())));
    } else if (geometry.geo_type == "cylinder") {
        /// TODO: use a true cylinder; a capsule stands in for it.
        const Eigen::Vector2f size = geometry.cylinder_size.value();
        return physics::ColliderShape(geometry::Capsule3f(size.x(), size.y()));
    } else if (geometry.geo_type == "capsule") {
        const Eigen::Vector2f size = geometry.capsule_size.value();
        return physics::ColliderShape(geometry::Capsule3f(size.x(), size.y()));
    }
    /// TODO: (xinyuy) use convexhull which decompose mesh
    return none;
}

} // namespace

Result<world::Entity, std::string> URDFLoader::spawn(world::World &world) const {
    const world::Entity root = spawnPart(world, name_, world::Entity{}, JointPose{});
    if (auto spawned = spawnParts(world, root); spawned.is_err()) {
        world.destroy(root).expect("a robot's root lives until it is spawned");
        return Err(std::move(spawned).unwrap_err());
    }
    return Ok(root);
}

Result<Unit, std::string> URDFLoader::spawnParts(world::World &world, world::Entity root) const {
    std::unordered_map<std::string, world::Entity> link_entities{{physics::kinematics::Skeleton::base_link, root}};
    std::vector<world::Entity> links;
    for (const auto &[name, link] : links_) {
        if (name == physics::kinematics::Skeleton::base_link) {
            continue;
        }
        auto inertia = linkInertia(link.inertial);
        if (!inertia) {
            return Err("link " + name + " of robot " + name_ + ": " + inertia.unwrap_err());
        }
        const world::Entity entity = spawnPart(world, name, root, JointPose{});
        world.set(entity, std::move(inertia).unwrap()).expect("a new link is alive");
        link_entities.emplace(name, entity);
        links.push_back(entity);
    }
    const auto linkEntity = [&](const std::string &name) -> Result<world::Entity, std::string> {
        const auto found = link_entities.find(name);
        if (found == link_entities.end()) {
            return Err("robot " + name_ + " has no link " + name);
        }
        return Ok(found->second);
    };

    for (const auto &[name, joint] : joints_) {
        auto parent = linkEntity(joint.parent_name);
        auto child = linkEntity(joint.child_name);
        auto rest = originPose(joint.origin);
        auto param = jointParam(joint);
        if (parent.is_err() || child.is_err() || rest.is_err() || param.is_err()) {
            return Err("joint " + name + ": " +
                       (parent.is_err()  ? parent.unwrap_err()
                        : child.is_err() ? child.unwrap_err()
                        : rest.is_err()  ? rest.unwrap_err()
                                         : param.unwrap_err()));
        }
        const world::Entity joint_entity = spawnPart(world, name, parent.unwrap(), rest.unwrap());
        world.set(joint_entity, physics::Joint{std::move(param).unwrap()}).expect("a new joint is alive");
        if (auto placed = world.set(child.unwrap(), ParentFromLocal{joint_entity, JointPose{}}); placed.is_err()) {
            return Err("joint " + name + ": " + placed.unwrap_err());
        }
    }

    // A record per URDF material, owned by the robot and drawn by every visual naming it.
    std::unordered_map<std::string, world::Entity> materials;
    for (const auto &[name, link] : links_) {
        const world::Entity link_entity = link_entities.at(name);
        int index = 0;
        for (const URDFVisual &visual : link.visual) {
            const std::string geo_name = visual.name.value_or(utils::format("{}_{}", name, index++));
            world::Entity &material = materials[visual.material.name];
            if (!material.valid()) {
                // URDF rgba.w is opacity (1 = opaque).
                render::material::LitMaterialDesc desc =
                    render::material::phongLitMaterial(visual.material.rgba.value_or(Eigen::Vector4f::Ones()));
                if (!visual.material.rgba.has_value() && visual.material.texture_path.has_value()) {
                    desc.base_color_map =
                        importTextureFile(visual.material.texture_path.value(), render::TextureContent::Color);
                }
                material =
                    Material::spawn(world, visual.material.name, root,
                                    importedMaterial(render::material::makeLitMaterial(desc), visual.material.name))
                        .expect("the robot root is alive")
                        .entity();
            }
            auto pose = originPose(visual.origin);
            if (pose.is_err()) {
                return Err("visual " + geo_name + ": " + pose.unwrap_err());
            }

            const std::string &geo_type = visual.geometry.geo_type;
            if (geo_type == "mesh") {
                std::filesystem::path path = visual.geometry.mesh_info.value().first;
                if (path_.has_parent_path()) {
                    path = path_.parent_path().append(path.string());
                }
                auto imported = importFile(path);
                if (!imported) {
                    VLogging.getLogger("URDF").VError("cannot load {}: {}", path, imported.unwrap_err());
                    continue;
                }
                auto scaled = utils::VectorScaleTransform<f64, 3>::from(
                    pose.unwrap().rotation(), visual.geometry.mesh_info.value().second.cast<f64>(),
                    pose.unwrap().translation());
                if (!scaled) {
                    return Err("visual " + geo_name + " has a mesh scale that is not invertible");
                }
                // The URDF material replaces the file's on every section.
                ImportedScene scene = std::move(imported).unwrap();
                scene.materials.clear();
                for (ImportedNode &node : scene.nodes) {
                    for (ImportedRenderer &renderer : node.renderers) {
                        renderer.materials.clear();
                        for (const render::GeometrySection &section : scene.meshes[renderer.mesh].geometry.sections) {
                            renderer.materials[section.slot] = 0;
                        }
                    }
                }
                const world::Entity placed = spawnPart(world, geo_name, link_entity, std::move(scaled).unwrap());
                auto resources = spawnResources(world, scene, placed);
                if (resources.is_err()) {
                    return Err("visual " + geo_name + ": " + resources.unwrap_err());
                }
                resources.unwrap().materials = {material};
                if (auto spawned = vernon::spawn(world, scene, resources.unwrap(), placed); spawned.is_err()) {
                    return Err("visual " + geo_name + ": " + spawned.unwrap_err());
                }
                continue;
            }

            // URDF cylinders and capsules lie along z, the shapes along y.
            const auto y_to_z = utils::Rotation<f64, 3>::from(
                                    Eigen::AngleAxisd(EIGEN_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix())
                                    .expect("a quarter turn is a rotation");
            Option<geometry::SurfaceMesh> shape;
            JointPose shape_pose = pose.unwrap();
            if (geo_type == "box") {
                shape = geometry::boxMesh(visual.geometry.box_size.value());
            } else if (geo_type == "cylinder") {
                const Eigen::Vector2f size = visual.geometry.cylinder_size.value();
                shape = geometry::cylinderMesh(size.x(), size.y());
                shape_pose = shape_pose * JointPose::from(y_to_z, Eigen::Vector3d::Zero()).expect("finite");
            } else if (geo_type == "sphere") {
                shape = geometry::sphereMesh(static_cast<f32>(visual.geometry.sphere_radius.value()));
            } else if (geo_type == "capsule") {
                const Eigen::Vector2f size = visual.geometry.capsule_size.value();
                shape = geometry::capsuleMesh(size.x(), size.y());
                shape_pose = shape_pose * JointPose::from(y_to_z, Eigen::Vector3d::Zero()).expect("finite");
            }
            if (!shape) {
                continue;
            }
            auto geometry = buildGeometry(std::move(*shape));
            if (geometry.is_err()) {
                return Err("visual " + geo_name + ": " + geometry.unwrap_err());
            }
            const world::Entity drawn = spawnPart(world, geo_name, link_entity, shape_pose);
            const Mesh mesh =
                Mesh::spawn(world, geo_name, drawn, std::move(geometry).unwrap()).expect("a new part is alive");
            world.set(drawn, MeshRenderer{mesh.entity(), {{0, material}}}).expect("a new part is alive");
        }

        index = 0;
        for (const URDFCollision &collision : link.collision) {
            const std::string geo_name = collision.name.value_or(utils::format("{}_collider_{}", name, index++));
            auto shape = colliderShape(collision.geometry);
            if (!shape) {
                continue;
            }
            auto pose = originPose(collision.origin);
            if (pose.is_err()) {
                return Err("collider " + geo_name + ": " + pose.unwrap_err());
            }
            const world::Entity collider = spawnPart(world, geo_name, link_entity, pose.unwrap());
            world.set(collider, physics::Collider{std::move(*shape), {}}).expect("a new part is alive");
        }
    }

    for (const auto &[name, frame] : frames_) {
        auto link = linkEntity(frame.link);
        if (link.is_err()) {
            return Err("frame " + name + ": " + link.unwrap_err());
        }
        spawnPart(world, name, link.unwrap(), JointPose::from({}, frame.xyz).expect("a frame's xyz is finite"));
    }

    if (auto articulated = physics::articulate(world, root, links); articulated.is_err()) {
        return Err("robot " + name_ + ": " + articulated.unwrap_err());
    }
    return Ok(unit);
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
