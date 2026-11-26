#include "robotics/urdf.h"

#include "tinyxml2.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>

namespace vernon {
namespace robotics {
namespace {

using tinyxml2::XMLElement;
using Model = UrdfModel;

std::string describe(const XMLElement &element) {
    const char *name = element.Attribute("name");
    return "<" + std::string(element.Name()) + (name != nullptr ? " name=\"" + std::string(name) + "\"" : "") +
           "> on line " + std::to_string(element.GetLineNum());
}

Result<std::string, std::string> required(const XMLElement &element, const char *attribute) {
    const char *value = element.Attribute(attribute);
    if (value == nullptr || *value == '\0') {
        return Err(describe(element) + " has no " + attribute);
    }
    return Ok(std::string(value));
}

Option<std::string> optional(const XMLElement &element, const char *attribute) {
    const char *value = element.Attribute(attribute);
    return value != nullptr ? Option<std::string>(std::string(value)) : none;
}

/// Exactly `count` finite numbers separated by whitespace.
Result<std::vector<f64>, std::string> numbers(const XMLElement &element, const char *attribute, const char *text,
                                              usize count) {
    std::vector<f64> values;
    const char *cursor = text;
    while (true) {
        while (*cursor == ' ' || *cursor == '\t' || *cursor == '\n' || *cursor == '\r') {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        char *end = nullptr;
        errno = 0;
        const f64 value = std::strtod(cursor, &end);
        if (end == cursor || errno == ERANGE || !std::isfinite(value) ||
            (*end != '\0' && *end != ' ' && *end != '\t' && *end != '\n' && *end != '\r')) {
            return Err(describe(element) + " has a " + attribute + " that is not " + std::to_string(count) +
                       " finite numbers: \"" + text + "\"");
        }
        values.push_back(value);
        cursor = end;
    }
    if (values.size() != count) {
        return Err(describe(element) + " has a " + attribute + " that is not " + std::to_string(count) +
                   " finite numbers: \"" + text + "\"");
    }
    return Ok(std::move(values));
}

Result<Option<f64>, std::string> optionalNumber(const XMLElement &element, const char *attribute) {
    const char *text = element.Attribute(attribute);
    if (text == nullptr) {
        return Ok(Option<f64>{});
    }
    auto parsed = numbers(element, attribute, text, 1);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    return Ok(Option<f64>(parsed.unwrap()[0]));
}

Result<f64, std::string> requiredNumber(const XMLElement &element, const char *attribute) {
    auto parsed = optionalNumber(element, attribute);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    if (!parsed.unwrap()) {
        return Err(describe(element) + " has no " + attribute);
    }
    return Ok(*parsed.unwrap());
}

Result<Eigen::Vector3d, std::string> vector3(const XMLElement &element, const char *attribute,
                                             const Eigen::Vector3d &fallback) {
    const char *text = element.Attribute(attribute);
    if (text == nullptr) {
        return Ok(Eigen::Vector3d(fallback));
    }
    auto parsed = numbers(element, attribute, text, 3);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    return Ok(Eigen::Vector3d(parsed.unwrap()[0], parsed.unwrap()[1], parsed.unwrap()[2]));
}

/// The `xyz` and `rpy` of `element` itself, as a frame has them.
Result<Model::Origin, std::string> pose(const XMLElement &element) {
    auto xyz = vector3(element, "xyz", Eigen::Vector3d::Zero());
    auto rpy = vector3(element, "rpy", Eigen::Vector3d::Zero());
    if (!xyz || !rpy) {
        return Err(xyz ? rpy.unwrap_err() : xyz.unwrap_err());
    }
    return Ok(Model::Origin{xyz.unwrap(), rpy.unwrap()});
}

/// The `<origin>` child of `element`; the identity without one.
Result<Model::Origin, std::string> origin(const XMLElement &element) {
    const XMLElement *child = element.FirstChildElement("origin");
    return child != nullptr ? pose(*child) : Result<Model::Origin, std::string>(Ok(Model::Origin{}));
}

Result<std::filesystem::path, std::string> file(const XMLElement &element, const std::filesystem::path &directory) {
    auto name = required(element, "filename");
    if (!name) {
        return Err(std::move(name).unwrap_err());
    }
    if (name.unwrap().rfind("package://", 0) == 0) {
        return Err(describe(element) + " names a ROS package file, which cannot be resolved: " + name.unwrap());
    }
    return Ok((directory / name.unwrap()).lexically_normal());
}

Result<Model::Geometry, std::string> geometry(const XMLElement &element, const std::filesystem::path &directory) {
    const XMLElement *holder = element.FirstChildElement("geometry");
    const XMLElement *shape = holder != nullptr ? holder->FirstChildElement() : nullptr;
    if (shape == nullptr) {
        return Err(describe(element) + " has no geometry");
    }
    const std::string type = shape->Name();
    if (type == "box") {
        auto size = vector3(*shape, "size", Eigen::Vector3d::Constant(-1.0));
        if (!size) {
            return Err(std::move(size).unwrap_err());
        }
        if ((size.unwrap().array() <= 0.0).any()) {
            return Err(describe(*shape) + " needs a positive size");
        }
        return Ok(Model::Geometry(Model::Box{size.unwrap()}));
    }
    if (type == "cylinder" || type == "capsule") {
        auto length = requiredNumber(*shape, "length");
        auto radius = requiredNumber(*shape, "radius");
        if (!length || !radius) {
            return Err(length ? radius.unwrap_err() : length.unwrap_err());
        }
        if (length.unwrap() < 0.0 || radius.unwrap() <= 0.0) {
            return Err(describe(*shape) + " needs a positive radius and a length that is not negative");
        }
        return Ok(type == "cylinder" ? Model::Geometry(Model::Cylinder{length.unwrap(), radius.unwrap()})
                                     : Model::Geometry(Model::Capsule{length.unwrap(), radius.unwrap()}));
    }
    if (type == "sphere") {
        auto radius = requiredNumber(*shape, "radius");
        if (!radius) {
            return Err(std::move(radius).unwrap_err());
        }
        if (radius.unwrap() <= 0.0) {
            return Err(describe(*shape) + " needs a positive radius");
        }
        return Ok(Model::Geometry(Model::Sphere{radius.unwrap()}));
    }
    if (type == "mesh") {
        auto path = file(*shape, directory);
        auto scale = vector3(*shape, "scale", Eigen::Vector3d::Ones());
        if (!path || !scale) {
            return Err(path ? scale.unwrap_err() : path.unwrap_err());
        }
        if ((scale.unwrap().array() == 0.0).any()) {
            return Err(describe(*shape) + " has a scale that is not invertible");
        }
        return Ok(Model::Geometry(Model::Mesh{path.unwrap(), scale.unwrap()}));
    }
    return Err(describe(*shape) + " is not a URDF geometry");
}

Result<Model::Material, std::string> material(const XMLElement &element, const std::filesystem::path &directory) {
    Model::Material parsed;
    parsed.name = optional(element, "name").value_or(std::string());
    if (const XMLElement *color = element.FirstChildElement("color")) {
        const char *text = color->Attribute("rgba");
        if (text == nullptr) {
            return Err(describe(*color) + " has no rgba");
        }
        auto rgba = numbers(*color, "rgba", text, 4);
        if (!rgba) {
            return Err(std::move(rgba).unwrap_err());
        }
        parsed.rgba = Eigen::Vector4d(rgba.unwrap()[0], rgba.unwrap()[1], rgba.unwrap()[2], rgba.unwrap()[3]);
    }
    if (const XMLElement *texture = element.FirstChildElement("texture")) {
        auto path = file(*texture, directory);
        if (!path) {
            return Err(std::move(path).unwrap_err());
        }
        parsed.texture = path.unwrap();
    }
    if (parsed.name.empty() && !parsed.rgba && !parsed.texture) {
        return Err(describe(element) + " has neither a name nor a definition");
    }
    return Ok(std::move(parsed));
}

bool defines(const Model::Material &material) { return material.rgba || material.texture; }

Result<Model::Inertial, std::string> inertial(const XMLElement &element) {
    Model::Inertial parsed;
    auto at = origin(element);
    if (!at) {
        return Err(std::move(at).unwrap_err());
    }
    parsed.origin = at.unwrap();
    if (const XMLElement *mass = element.FirstChildElement("mass")) {
        auto value = requiredNumber(*mass, "value");
        if (!value) {
            return Err(std::move(value).unwrap_err());
        }
        parsed.mass = value.unwrap();
    }
    if (const XMLElement *inertia = element.FirstChildElement("inertia")) {
        const std::array<std::pair<const char *, std::pair<int, int>>, 6> moments{
            {{"ixx", {0, 0}}, {"ixy", {0, 1}}, {"ixz", {0, 2}}, {"iyy", {1, 1}}, {"iyz", {1, 2}}, {"izz", {2, 2}}}};
        for (const auto &[attribute, at_index] : moments) {
            auto value = optionalNumber(*inertia, attribute);
            if (!value) {
                return Err(std::move(value).unwrap_err());
            }
            parsed.inertia(at_index.first, at_index.second) = parsed.inertia(at_index.second, at_index.first) =
                value.unwrap().value_or(0.0);
        }
    }
    return Ok(parsed);
}

Result<Model::Link, std::string> readLink(const XMLElement &element, const std::filesystem::path &directory) {
    Model::Link parsed;
    auto name = required(element, "name");
    if (!name) {
        return Err(std::move(name).unwrap_err());
    }
    parsed.name = name.unwrap();
    if (const XMLElement *mass = element.FirstChildElement("inertial")) {
        auto read = inertial(*mass);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        parsed.inertial = read.unwrap();
    }
    for (const XMLElement *visual = element.FirstChildElement("visual"); visual != nullptr;
         visual = visual->NextSiblingElement("visual")) {
        Model::Visual read;
        read.name = optional(*visual, "name");
        auto at = origin(*visual);
        auto shape = geometry(*visual, directory);
        if (!at || !shape) {
            return Err(at ? shape.unwrap_err() : at.unwrap_err());
        }
        read.origin = at.unwrap();
        read.geometry = shape.unwrap();
        if (const XMLElement *used = visual->FirstChildElement("material")) {
            auto parsed_material = material(*used, directory);
            if (!parsed_material) {
                return Err(std::move(parsed_material).unwrap_err());
            }
            read.material = parsed_material.unwrap();
        }
        parsed.visuals.push_back(std::move(read));
    }
    for (const XMLElement *collision = element.FirstChildElement("collision"); collision != nullptr;
         collision = collision->NextSiblingElement("collision")) {
        Model::Collision read;
        read.name = optional(*collision, "name");
        auto at = origin(*collision);
        auto shape = geometry(*collision, directory);
        if (!at || !shape) {
            return Err(at ? shape.unwrap_err() : at.unwrap_err());
        }
        read.origin = at.unwrap();
        read.geometry = shape.unwrap();
        parsed.collisions.push_back(std::move(read));
    }
    return Ok(std::move(parsed));
}

Result<Model::JointType, std::string> jointType(const XMLElement &element) {
    auto type = required(element, "type");
    if (!type) {
        return Err(std::move(type).unwrap_err());
    }
    const std::array<std::pair<std::string_view, Model::JointType>, 6> types{
        {{"revolute", Model::JointType::Revolute},
         {"continuous", Model::JointType::Continuous},
         {"prismatic", Model::JointType::Prismatic},
         {"fixed", Model::JointType::Fixed},
         {"floating", Model::JointType::Floating},
         {"planar", Model::JointType::Planar}}};
    const auto found =
        std::find_if(types.begin(), types.end(), [&](const auto &named) { return named.first == type.unwrap(); });
    if (found == types.end()) {
        return Err(describe(element) + " has an unknown type " + type.unwrap());
    }
    return Ok(found->second);
}

Result<std::string, std::string> linkOf(const XMLElement &element, const char *child) {
    const XMLElement *named = element.FirstChildElement(child);
    if (named == nullptr) {
        return Err(describe(element) + " has no " + child);
    }
    return required(*named, "link");
}

Result<Model::Joint, std::string> readJoint(const XMLElement &element) {
    Model::Joint parsed;
    auto name = required(element, "name");
    auto type = jointType(element);
    auto parent = linkOf(element, "parent");
    auto child = linkOf(element, "child");
    auto at = origin(element);
    if (!name || !type || !parent || !child || !at) {
        return Err(!name     ? name.unwrap_err()
                   : !type   ? type.unwrap_err()
                   : !parent ? parent.unwrap_err()
                   : !child  ? child.unwrap_err()
                             : at.unwrap_err());
    }
    parsed.name = name.unwrap();
    parsed.type = type.unwrap();
    parsed.parent = parent.unwrap();
    parsed.child = child.unwrap();
    parsed.origin = at.unwrap();
    if (const XMLElement *axis = element.FirstChildElement("axis")) {
        auto xyz = vector3(*axis, "xyz", Eigen::Vector3d::UnitX());
        if (!xyz) {
            return Err(std::move(xyz).unwrap_err());
        }
        if (xyz.unwrap().norm() < 1e-12) {
            return Err(describe(*axis) + " of joint " + parsed.name + " has no direction");
        }
        parsed.axis = xyz.unwrap().normalized();
    }
    if (const XMLElement *limit = element.FirstChildElement("limit")) {
        for (auto [attribute, value] :
             {std::make_pair("lower", &parsed.lower), std::make_pair("upper", &parsed.upper),
              std::make_pair("effort", &parsed.effort), std::make_pair("velocity", &parsed.velocity)}) {
            auto read = optionalNumber(*limit, attribute);
            if (!read) {
                return Err(std::move(read).unwrap_err());
            }
            *value = read.unwrap();
        }
        if (parsed.lower && parsed.upper && *parsed.lower > *parsed.upper) {
            return Err(describe(*limit) + " of joint " + parsed.name + " has a lower limit above its upper");
        }
    }
    if (const XMLElement *dynamics = element.FirstChildElement("dynamics")) {
        auto damping = optionalNumber(*dynamics, "damping");
        auto friction = optionalNumber(*dynamics, "friction");
        if (!damping || !friction) {
            return Err(damping ? friction.unwrap_err() : damping.unwrap_err());
        }
        parsed.damping = damping.unwrap().value_or(0.0);
        parsed.friction = friction.unwrap().value_or(0.0);
        if (parsed.damping < 0.0 || parsed.friction < 0.0) {
            return Err(describe(*dynamics) + " of joint " + parsed.name + " is negative");
        }
    }
    if (const XMLElement *mimic = element.FirstChildElement("mimic")) {
        auto joint = required(*mimic, "joint");
        auto multiplier = optionalNumber(*mimic, "multiplier");
        auto offset = optionalNumber(*mimic, "offset");
        if (!joint || !multiplier || !offset) {
            return Err(!joint ? joint.unwrap_err() : !multiplier ? multiplier.unwrap_err() : offset.unwrap_err());
        }
        parsed.mimic =
            Model::Joint::Mimic{joint.unwrap(), multiplier.unwrap().value_or(1.0), offset.unwrap().value_or(0.0)};
    }
    return Ok(std::move(parsed));
}

Result<Model::Transmission, std::string> transmission(const XMLElement &element) {
    Model::Transmission parsed;
    parsed.name = optional(element, "name").value_or(std::string());
    for (const XMLElement *joint = element.FirstChildElement("joint"); joint != nullptr;
         joint = joint->NextSiblingElement("joint")) {
        auto name = required(*joint, "name");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        parsed.joints.push_back(name.unwrap());
    }
    for (const XMLElement *actuator = element.FirstChildElement("actuator"); actuator != nullptr;
         actuator = actuator->NextSiblingElement("actuator")) {
        auto name = required(*actuator, "name");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        parsed.actuators.push_back(name.unwrap());
    }
    if (const XMLElement *reduction = element.FirstChildElement("mechanicalReduction")) {
        const char *text = reduction->GetText();
        auto value = numbers(*reduction, "value", text != nullptr ? text : "", 1);
        if (!value) {
            return Err(std::move(value).unwrap_err());
        }
        if (value.unwrap()[0] == 0.0) {
            return Err(describe(*reduction) + " is zero");
        }
        parsed.mechanical_reduction = value.unwrap()[0];
    }
    if (parsed.joints.empty()) {
        return Err(describe(element) + " names no joint");
    }
    return Ok(std::move(parsed));
}

Result<Model::Frame, std::string> frame(const XMLElement &element) {
    auto name = required(element, "name");
    auto link_name = required(element, "link");
    auto at = pose(element);
    if (!name || !link_name || !at) {
        return Err(!name ? name.unwrap_err() : !link_name ? link_name.unwrap_err() : at.unwrap_err());
    }
    return Ok(Model::Frame{name.unwrap(), link_name.unwrap(), at.unwrap()});
}

template <typename T> Result<Unit, std::string> append(std::vector<T> &elements, Result<T, std::string> parsed) {
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    elements.push_back(std::move(parsed).unwrap());
    return Ok(unit);
}

/// Replaces each visual's material that only names one by its definition: a top-level material, else the first
/// visual defining one of that name.
Result<Unit, std::string> resolveMaterials(Model &model) {
    std::map<std::string, Model::Material> defined;
    for (const Model::Material &material : model.materials) {
        if (!defines(material)) {
            return Err("material " + material.name + " of robot " + model.name + " has no color or texture");
        }
        if (!defined.emplace(material.name, material).second) {
            return Err("robot " + model.name + " defines material " + material.name + " twice");
        }
    }
    for (const Model::Link &link : model.links) {
        for (const Model::Visual &visual : link.visuals) {
            if (visual.material && !visual.material->name.empty() && defines(*visual.material)) {
                defined.emplace(visual.material->name, *visual.material);
            }
        }
    }
    for (Model::Link &link : model.links) {
        for (Model::Visual &visual : link.visuals) {
            if (!visual.material || defines(*visual.material)) {
                continue;
            }
            const auto found = defined.find(visual.material->name);
            if (found == defined.end()) {
                return Err("a visual of link " + link.name + " uses material " + visual.material->name +
                           ", which robot " + model.name + " does not define");
            }
            visual.material = found->second;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> checkNames(const Model &model) {
    std::set<std::string> links;
    for (const Model::Link &link : model.links) {
        if (!links.insert(link.name).second) {
            return Err("robot " + model.name + " has two links named " + link.name);
        }
    }
    links.insert(UrdfModel::world_link);
    std::set<std::string> joints;
    std::set<std::string> children;
    for (const Model::Joint &joint : model.joints) {
        if (!joints.insert(joint.name).second) {
            return Err("robot " + model.name + " has two joints named " + joint.name);
        }
        if (joint.child == UrdfModel::world_link) {
            return Err("joint " + joint.name + " of robot " + model.name + " moves the world");
        }
        for (const std::string *end : {&joint.parent, &joint.child}) {
            if (links.count(*end) == 0) {
                return Err("joint " + joint.name + " of robot " + model.name + " names link " + *end +
                           ", which the robot does not have");
            }
        }
        if (!children.insert(joint.child).second) {
            return Err("link " + joint.child + " of robot " + model.name + " is the child of two joints");
        }
    }
    for (const Model::Frame &frame : model.frames) {
        if (links.count(frame.link) == 0) {
            return Err("frame " + frame.name + " of robot " + model.name + " is on link " + frame.link +
                       ", which the robot does not have");
        }
    }
    return Ok(unit);
}

} // namespace

Result<UrdfModel, std::string> UrdfModel::read(const std::filesystem::path &path) {
    tinyxml2::XMLDocument document;
    if (document.LoadFile(path.string().c_str()) != tinyxml2::XML_SUCCESS) {
        return Err("cannot read URDF " + path.string() + ": " + document.ErrorStr());
    }
    const XMLElement *robot = document.RootElement();
    if (robot == nullptr || std::string(robot->Name()) != "robot") {
        return Err("URDF " + path.string() + " is not a <robot>");
    }
    const auto fail = [&](const std::string &message) -> Result<UrdfModel, std::string> {
        return Err("URDF " + path.string() + ": " + message);
    };
    UrdfModel model;
    auto name = required(*robot, "name");
    if (!name) {
        return fail(name.unwrap_err());
    }
    model.name = name.unwrap();
    model.path = path;
    const std::filesystem::path directory = path.parent_path();
    for (const XMLElement *element = robot->FirstChildElement(); element != nullptr;
         element = element->NextSiblingElement()) {
        const std::string type = element->Name();
        Result<Unit, std::string> parsed = Ok(unit);
        if (type == "link") {
            parsed = append(model.links, readLink(*element, directory));
        } else if (type == "joint") {
            parsed = append(model.joints, readJoint(*element));
        } else if (type == "transmission") {
            parsed = append(model.transmissions, transmission(*element));
        } else if (type == "frame") {
            parsed = append(model.frames, frame(*element));
        } else if (type == "material") {
            parsed = append(model.materials, material(*element, directory));
        }
        if (!parsed) {
            return fail(parsed.unwrap_err());
        }
    }
    for (auto checked : {checkNames(model), resolveMaterials(model)}) {
        if (!checked) {
            return fail(checked.unwrap_err());
        }
    }
    return Ok(std::move(model));
}

const UrdfModel::Link *UrdfModel::link(const std::string &name) const {
    const auto found = std::find_if(links.begin(), links.end(), [&](const Link &link) { return link.name == name; });
    return found != links.end() ? &*found : nullptr;
}

const UrdfModel::Joint *UrdfModel::jointInto(const std::string &link) const {
    const auto found =
        std::find_if(joints.begin(), joints.end(), [&](const Joint &joint) { return joint.child == link; });
    return found != joints.end() ? &*found : nullptr;
}

const UrdfModel::Joint *UrdfModel::joint(const std::string &name) const {
    const auto found =
        std::find_if(joints.begin(), joints.end(), [&](const Joint &joint) { return joint.name == name; });
    return found != joints.end() ? &*found : nullptr;
}

std::vector<std::filesystem::path> UrdfModel::files() const {
    std::vector<std::filesystem::path> referenced;
    for (const Material &material : materials) {
        if (material.texture) {
            referenced.push_back(*material.texture);
        }
    }
    for (const Link &link : links) {
        for (const Visual &visual : link.visuals) {
            if (const auto *mesh = std::get_if<Mesh>(&visual.geometry)) {
                referenced.push_back(mesh->file);
            }
            if (visual.material && visual.material->texture) {
                referenced.push_back(*visual.material->texture);
            }
        }
        for (const Collision &collision : link.collisions) {
            if (const auto *mesh = std::get_if<Mesh>(&collision.geometry)) {
                referenced.push_back(mesh->file);
            }
        }
    }
    std::sort(referenced.begin(), referenced.end());
    referenced.erase(std::unique(referenced.begin(), referenced.end()), referenced.end());
    return referenced;
}

} // namespace robotics
} // namespace vernon
