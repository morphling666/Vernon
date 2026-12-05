#include "model/skeleton_document.h"

#include "model/document_json.h"

#include <algorithm>
#include <array>
#include <map>

namespace vernon {
namespace {

using namespace document;

constexpr i64 skeleton_document_version = 1;

constexpr std::array<std::pair<JointType, std::string_view>, 6> joint_types{{{JointType::Fixed, "fixed"},
                                                                             {JointType::Revolute, "revolute"},
                                                                             {JointType::Prismatic, "prismatic"},
                                                                             {JointType::Free, "free"},
                                                                             {JointType::Affine, "affine"},
                                                                             {JointType::Ball, "ball"}}};

std::string_view jointTypeName(JointType type) {
    return std::find_if(joint_types.begin(), joint_types.end(), [&](const auto &entry) { return entry.first == type; })
        ->second;
}

bool axial(JointType type) { return type == JointType::Revolute || type == JointType::Prismatic; }

Result<Option<physics::SoftConstraint>, std::string> optionalSoftness(const Json &json, const std::string &what) {
    if (!json.contains("softness")) {
        return Ok(Option<physics::SoftConstraint>(none));
    }
    auto softness = softConstraint(json.at("softness"), what + " softness");
    if (!softness) {
        return Err(std::move(softness).unwrap_err());
    }
    return Ok(Option<physics::SoftConstraint>(softness.unwrap()));
}

Result<Option<physics::Interval>, std::string> optionalInterval(const Json &json, std::string_view key,
                                                                const std::string &what) {
    if (!json.contains(key)) {
        return Ok(Option<physics::Interval>(none));
    }
    auto range = interval(json, key, what);
    if (!range) {
        return Err(std::move(range).unwrap_err());
    }
    return Ok(Option<physics::Interval>(range.unwrap()));
}

Result<Option<std::string>, std::string> optionalText(const Json &json, std::string_view key, const std::string &what) {
    if (!json.contains(key)) {
        return Ok(Option<std::string>(none));
    }
    auto value = text(json, key, what);
    if (!value) {
        return Err(std::move(value).unwrap_err());
    }
    return Ok(Option<std::string>(value.unwrap()));
}

Result<SkeletonAsset::Joint, std::string> parseJoint(const Json &json, const std::string &bone,
                                                     const std::string &what) {
    if (auto keys = onlyKeys(
            json, {"name", "type", "axis", "range", "damping", "frictionloss", "stiffness", "springref", "armature"},
            what);
        !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    SkeletonAsset::Joint joint;
    joint.name = bone;
    if (json.contains("name")) {
        auto name = text(json, "name", what);
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        joint.name = name.unwrap();
    }
    if (json.contains("type")) {
        const Json &type = json.at("type");
        const auto found = std::find_if(joint_types.begin(), joint_types.end(), [&](const auto &entry) {
            return type.is_string() && type.get<std::string>() == entry.second;
        });
        if (found == joint_types.end()) {
            return Err(what + " has an unknown type");
        }
        joint.type = found->first;
    }
    if (json.contains("axis")) {
        auto axis = numbers<3>(json, "axis", what);
        if (!axis || !(axis.unwrap().norm() > 0.0)) {
            return Err(what + " needs a nonzero axis of three numbers");
        }
        joint.axis = axis.unwrap().normalized();
    }
    auto range = optionalInterval(json, "range", what);
    if (!range) {
        return Err(std::move(range).unwrap_err());
    }
    joint.range = range.unwrap();
    for (auto [key, value] :
         std::initializer_list<std::pair<std::string_view, f64 *>>{{"damping", &joint.damping},
                                                                   {"frictionloss", &joint.frictionloss},
                                                                   {"stiffness", &joint.stiffness},
                                                                   {"springref", &joint.springref},
                                                                   {"armature", &joint.armature}}) {
        auto parsed = numberOr(json, key, 0.0, what);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        *value = parsed.unwrap();
    }
    return Ok(std::move(joint));
}

OrderedJson jointJson(const SkeletonAsset::Joint &joint, const std::string &bone) {
    OrderedJson json = OrderedJson::object();
    if (joint.name != bone) {
        json["name"] = joint.name;
    }
    if (joint.type != JointType::Affine) {
        json["type"] = jointTypeName(joint.type);
    }
    if (axial(joint.type) || !joint.axis.isApprox(Eigen::Vector3d::UnitZ(), 0.0)) {
        json["axis"] = array(joint.axis);
    }
    if (joint.range) {
        json["range"] = intervalJson(*joint.range);
    }
    for (auto [key, value] : std::initializer_list<std::pair<const char *, f64>>{{"damping", joint.damping},
                                                                                 {"frictionloss", joint.frictionloss},
                                                                                 {"stiffness", joint.stiffness},
                                                                                 {"springref", joint.springref},
                                                                                 {"armature", joint.armature}}) {
        if (value != 0.0) {
            json[key] = value;
        }
    }
    return json;
}

Result<physics::LoopConstraint, std::string> parseLoop(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"kind", "link_a", "link_b", "frame_a", "frame_b", "softness"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    physics::LoopConstraint loop;
    auto kind = text(json, "kind", what);
    if (!kind || (kind.unwrap() != "weld" && kind.unwrap() != "ball")) {
        return Err(what + " needs a kind of \"weld\" or \"ball\"");
    }
    loop.kind = kind.unwrap() == "weld" ? physics::LoopConstraint::Kind::Weld : physics::LoopConstraint::Kind::Ball;
    auto link_a = text(json, "link_a", what);
    auto link_b = optionalText(json, "link_b", what);
    auto softness = optionalSoftness(json, what);
    if (!link_a || !link_b || !softness) {
        return Err(!link_a ? link_a.unwrap_err() : !link_b ? link_b.unwrap_err() : softness.unwrap_err());
    }
    loop.link_a = link_a.unwrap();
    loop.link_b = link_b.unwrap();
    loop.softness = softness.unwrap();
    for (auto [key, frame] : std::initializer_list<std::pair<const char *, physics::kinematics::JointPose *>>{
             {"frame_a", &loop.frame_a}, {"frame_b", &loop.frame_b}}) {
        if (json.contains(key)) {
            auto parsed = parseRigid(json.at(key), what + " " + key);
            if (!parsed) {
                return Err(std::move(parsed).unwrap_err());
            }
            *frame = parsed.unwrap();
        }
    }
    return Ok(std::move(loop));
}

OrderedJson loopJson(const physics::LoopConstraint &loop) {
    OrderedJson json = {{"kind", loop.kind == physics::LoopConstraint::Kind::Weld ? "weld" : "ball"},
                        {"link_a", loop.link_a}};
    if (loop.link_b) {
        json["link_b"] = *loop.link_b;
    }
    for (auto [key, frame] : std::initializer_list<std::pair<const char *, const physics::kinematics::JointPose *>>{
             {"frame_a", &loop.frame_a}, {"frame_b", &loop.frame_b}}) {
        OrderedJson pose = OrderedJson::object();
        writeTransform(pose, SpaceTransform(*frame));
        if (!pose.empty()) {
            json[key] = std::move(pose);
        }
    }
    if (loop.softness) {
        json["softness"] = softConstraintJson(*loop.softness);
    }
    return json;
}

Result<physics::FixedTendon, std::string> parseTendon(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(
            json, {"name", "joints", "range", "stiffness", "spring", "damping", "frictionloss", "softness"}, what);
        !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    physics::FixedTendon tendon;
    auto name = text(json, "name", what);
    auto joints = entries(json, "joints");
    auto range = optionalInterval(json, "range", what);
    auto softness = optionalSoftness(json, what);
    if (!name || !joints || !range || !softness) {
        return Err(!name     ? name.unwrap_err()
                   : !joints ? what + ": " + joints.unwrap_err()
                   : !range  ? range.unwrap_err()
                             : softness.unwrap_err());
    }
    tendon.name = name.unwrap();
    tendon.range = range.unwrap();
    tendon.softness = softness.unwrap();
    for (const Json &entry : joints.unwrap()) {
        if (auto keys = onlyKeys(entry, {"joint", "coefficient"}, what + " joint"); !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        auto joint = text(entry, "joint", what + " joint");
        auto coefficient = number(entry, "coefficient", what + " joint");
        if (!joint || !coefficient) {
            return Err(!joint ? joint.unwrap_err() : coefficient.unwrap_err());
        }
        tendon.joints.emplace_back(joint.unwrap(), coefficient.unwrap());
    }
    if (json.contains("spring")) {
        auto spring = interval(json, "spring", what);
        if (!spring) {
            return Err(std::move(spring).unwrap_err());
        }
        tendon.spring = spring.unwrap();
    }
    for (auto [key, value] : std::initializer_list<std::pair<std::string_view, f64 *>>{
             {"stiffness", &tendon.stiffness}, {"damping", &tendon.damping}, {"frictionloss", &tendon.frictionloss}}) {
        auto parsed = numberOr(json, key, 0.0, what);
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        *value = parsed.unwrap();
    }
    return Ok(std::move(tendon));
}

OrderedJson tendonJson(const physics::FixedTendon &tendon) {
    OrderedJson joints = OrderedJson::array();
    for (const auto &[joint, coefficient] : tendon.joints) {
        joints.push_back({{"joint", joint}, {"coefficient", coefficient}});
    }
    OrderedJson json = {{"name", tendon.name}, {"joints", std::move(joints)}};
    if (tendon.range) {
        json["range"] = intervalJson(*tendon.range);
    }
    if (tendon.spring.lower != 0.0 || tendon.spring.upper != 0.0) {
        json["spring"] = intervalJson(tendon.spring);
    }
    for (auto [key, value] : std::initializer_list<std::pair<const char *, f64>>{
             {"stiffness", tendon.stiffness}, {"damping", tendon.damping}, {"frictionloss", tendon.frictionloss}}) {
        if (value != 0.0) {
            json[key] = value;
        }
    }
    if (tendon.softness) {
        json["softness"] = softConstraintJson(*tendon.softness);
    }
    return json;
}

Result<physics::Coupling, std::string> parseCoupling(const Json &json, const std::string &what) {
    if (auto keys = onlyKeys(json, {"kind", "first", "second", "polynomial", "softness"}, what); !keys) {
        return Err(std::move(keys).unwrap_err());
    }
    physics::Coupling coupling;
    auto kind = text(json, "kind", what);
    if (!kind || (kind.unwrap() != "joint" && kind.unwrap() != "tendon")) {
        return Err(what + " needs a kind of \"joint\" or \"tendon\"");
    }
    coupling.kind = kind.unwrap() == "joint" ? physics::Coupling::Kind::Joint : physics::Coupling::Kind::Tendon;
    auto first = text(json, "first", what);
    auto second = optionalText(json, "second", what);
    auto softness = optionalSoftness(json, what);
    if (!first || !second || !softness) {
        return Err(!first ? first.unwrap_err() : !second ? second.unwrap_err() : softness.unwrap_err());
    }
    coupling.first = first.unwrap();
    coupling.second = second.unwrap();
    coupling.softness = softness.unwrap();
    if (json.contains("polynomial")) {
        auto polynomial = numbers<5>(json, "polynomial", what);
        if (!polynomial) {
            return Err(std::move(polynomial).unwrap_err());
        }
        std::copy(polynomial.unwrap().data(), polynomial.unwrap().data() + 5, coupling.polynomial.begin());
    }
    return Ok(std::move(coupling));
}

OrderedJson couplingJson(const physics::Coupling &coupling) {
    OrderedJson json = {{"kind", coupling.kind == physics::Coupling::Kind::Joint ? "joint" : "tendon"},
                        {"first", coupling.first}};
    if (coupling.second) {
        json["second"] = *coupling.second;
    }
    if (coupling.polynomial != physics::Coupling{}.polynomial) {
        json["polynomial"] = coupling.polynomial;
    }
    if (coupling.softness) {
        json["softness"] = softConstraintJson(*coupling.softness);
    }
    return json;
}

/// Parses each entry of the optional array `json[key]` into `out`.
template <typename T, typename Parse>
Result<Unit, std::string> parseAll(const Json &json, std::string_view key, Parse parse, std::vector<T> &out) {
    auto all = entries(json, key);
    if (!all) {
        return Err(std::move(all).unwrap_err());
    }
    for (usize index = 0; index < all.unwrap().size(); ++index) {
        auto parsed = parse(all.unwrap()[index], std::string(key) + " entry " + std::to_string(index));
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
        out.push_back(std::move(parsed).unwrap());
    }
    return Ok(unit);
}

} // namespace

Result<SkeletonDocument, std::string> SkeletonDocument::parse(const nlohmann::json &json) {
    if (auto header = asset::checkDocument(json, "skeleton", skeleton_document_version,
                                           {"schema_version", "type", "id", "bones", "loops", "tendons", "couplings"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    SkeletonDocument document;
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    document.id = id.unwrap();
    SkeletonAsset &skeleton = document.skeleton;
    auto bones = entries(json, "bones");
    if (!bones) {
        return Err(std::move(bones).unwrap_err());
    }
    std::map<std::string, usize> earlier;
    for (const Json &entry : bones.unwrap()) {
        auto name = text(entry, "name", "a bone");
        if (!name) {
            return Err(std::move(name).unwrap_err());
        }
        const std::string what = "bone '" + name.unwrap() + "'";
        if (auto keys =
                onlyKeys(entry, {"name", "parent", "joint", "translation", "rotation", "scale", "linear"}, what);
            !keys) {
            return Err(std::move(keys).unwrap_err());
        }
        SkeletonAsset::Bone bone;
        bone.name = name.unwrap();
        if (entry.contains("parent")) {
            auto parent = text(entry, "parent", what);
            if (!parent || earlier.count(parent.unwrap()) == 0) {
                return Err(what + " needs a parent that is an earlier bone's name");
            }
            bone.parent = earlier.at(parent.unwrap());
        }
        auto pose = parseTransform(entry, what);
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        bone.parent_from_local = pose.unwrap();
        auto joint =
            parseJoint(entry.contains("joint") ? entry.at("joint") : Json::object(), bone.name, what + " joint");
        if (!joint) {
            return Err(std::move(joint).unwrap_err());
        }
        if (!earlier.emplace(bone.name, skeleton.bones.size()).second) {
            return Err("two bones are named '" + bone.name + "'");
        }
        skeleton.bones.push_back(std::move(bone));
        skeleton.joints.push_back(std::move(joint).unwrap());
    }
    physics::ArticulationConstraints &constraints = skeleton.constraints;
    for (auto parsed : {parseAll(json, "loops", parseLoop, constraints.loops),
                        parseAll(json, "tendons", parseTendon, constraints.tendons),
                        parseAll(json, "couplings", parseCoupling, constraints.couplings)}) {
        if (!parsed) {
            return Err(std::move(parsed).unwrap_err());
        }
    }
    if (auto valid = skeleton.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(document));
}

nlohmann::ordered_json SkeletonDocument::json() const {
    OrderedJson bones = OrderedJson::array();
    for (usize index = 0; index < skeleton.bones.size(); ++index) {
        const SkeletonAsset::Bone &bone = skeleton.bones[index];
        OrderedJson entry = {{"name", bone.name}};
        if (bone.parent) {
            entry["parent"] = skeleton.bones[*bone.parent].name;
        }
        writeTransform(entry, bone.parent_from_local);
        OrderedJson joint = jointJson(skeleton.joints[index], bone.name);
        if (!joint.empty()) {
            entry["joint"] = std::move(joint);
        }
        bones.push_back(std::move(entry));
    }
    OrderedJson json = {{"schema_version", skeleton_document_version},
                        {"type", "skeleton"},
                        {"id", id.string()},
                        {"bones", std::move(bones)}};
    const auto writeAll = [&](const char *key, const auto &values, const auto &write) {
        if (!values.empty()) {
            OrderedJson out = OrderedJson::array();
            for (const auto &value : values) {
                out.push_back(write(value));
            }
            json[key] = std::move(out);
        }
    };
    writeAll("loops", skeleton.constraints.loops, loopJson);
    writeAll("tendons", skeleton.constraints.tendons, tendonJson);
    writeAll("couplings", skeleton.constraints.couplings, couplingJson);
    return json;
}

} // namespace vernon
