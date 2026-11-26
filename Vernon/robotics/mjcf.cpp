#include "robotics/mjcf.h"

#include "tinyxml2.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>

namespace vernon {
namespace robotics {
namespace {

using tinyxml2::XMLDocument;
using tinyxml2::XMLElement;
using tinyxml2::XMLNode;
using Model = MjcfModel;

std::string describe(const XMLElement &element) {
    const char *name = element.Attribute("name");
    std::string described =
        "<" + std::string(element.Name()) + (name != nullptr ? " name=\"" + std::string(name) + "\"" : "") + ">";
    if (element.GetLineNum() > 0) {
        described += " on line " + std::to_string(element.GetLineNum());
    }
    return described;
}

Option<std::string> text(const XMLElement &element, const char *attribute) {
    const char *value = element.Attribute(attribute);
    return value != nullptr ? Option<std::string>(std::string(value)) : none;
}

/// Between `least` and `most` finite numbers separated by whitespace; none for an absent attribute.
Result<Option<std::vector<f64>>, std::string> list(const XMLElement &element, const char *attribute, usize least,
                                                   usize most) {
    const char *value = element.Attribute(attribute);
    if (value == nullptr) {
        return Ok(Option<std::vector<f64>>{});
    }
    std::vector<f64> values;
    const char *cursor = value;
    const auto fail = [&]() -> Result<Option<std::vector<f64>>, std::string> {
        const std::string count =
            least == most ? std::to_string(least) : std::to_string(least) + " to " + std::to_string(most);
        return Err(describe(element) + " has a " + attribute + " that is not " + count + " finite numbers: \"" + value +
                   "\"");
    };
    while (true) {
        while (std::isspace(static_cast<unsigned char>(*cursor)) != 0) {
            ++cursor;
        }
        if (*cursor == '\0') {
            break;
        }
        char *end = nullptr;
        errno = 0;
        const f64 parsed = std::strtod(cursor, &end);
        if (end == cursor || errno == ERANGE || !std::isfinite(parsed) ||
            (*end != '\0' && std::isspace(static_cast<unsigned char>(*end)) == 0)) {
            return fail();
        }
        values.push_back(parsed);
        cursor = end;
    }
    if (values.size() < least || values.size() > most) {
        return fail();
    }
    return Ok(Option<std::vector<f64>>(std::move(values)));
}

template <typename T> Result<Unit, std::string> number(const XMLElement &element, const char *attribute, T &value) {
    auto parsed = list(element, attribute, 1, 1);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    if (parsed.unwrap()) {
        value = static_cast<T>((*parsed.unwrap())[0]);
    }
    return Ok(unit);
}

Result<Unit, std::string> number(const XMLElement &element, const char *attribute, Option<f64> &value) {
    f64 read{};
    const bool present = element.Attribute(attribute) != nullptr;
    if (auto parsed = number(element, attribute, read); !parsed) {
        return parsed;
    }
    if (present) {
        value = read;
    }
    return Ok(unit);
}

/// A non-negative integer attribute, as `contype` and `conaffinity` are bit sets.
Result<Unit, std::string> bits(const XMLElement &element, const char *attribute, u32 &value) {
    f64 read = value;
    if (auto parsed = number(element, attribute, read); !parsed) {
        return parsed;
    }
    if (read < 0.0 || read != std::floor(read) || read > 4294967295.0) {
        return Err(describe(element) + " has a " + attribute + " that is not a 32-bit set");
    }
    value = static_cast<u32>(read);
    return Ok(unit);
}

Result<Unit, std::string> integer(const XMLElement &element, const char *attribute, i32 &value) {
    f64 read = value;
    if (auto parsed = number(element, attribute, read); !parsed) {
        return parsed;
    }
    if (read != std::floor(read) || std::abs(read) > 2147483647.0) {
        return Err(describe(element) + " has a " + attribute + " that is not an integer");
    }
    value = static_cast<i32>(read);
    return Ok(unit);
}

/// The first numbers of `values` the attribute gives, at least one; MuJoCo keeps the rest as they were.
template <usize N>
Result<Unit, std::string> leading(const XMLElement &element, const char *attribute, std::array<f64, N> &values) {
    auto parsed = list(element, attribute, 1, N);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    if (parsed.unwrap()) {
        std::copy(parsed.unwrap()->begin(), parsed.unwrap()->end(), values.begin());
    }
    return Ok(unit);
}

template <int N>
Result<Unit, std::string> fixedList(const XMLElement &element, const char *attribute, Eigen::Matrix<f64, N, 1> &value) {
    auto parsed = list(element, attribute, N, N);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    if (parsed.unwrap()) {
        value = Eigen::Map<const Eigen::Matrix<f64, N, 1>>(parsed.unwrap()->data());
    }
    return Ok(unit);
}

template <int N>
Result<Unit, std::string> fixedList(const XMLElement &element, const char *attribute,
                                    Option<Eigen::Matrix<f64, N, 1>> &value) {
    if (element.Attribute(attribute) == nullptr) {
        return Ok(unit);
    }
    Eigen::Matrix<f64, N, 1> read;
    if (auto parsed = fixedList<N>(element, attribute, read); !parsed) {
        return parsed;
    }
    value = read;
    return Ok(unit);
}

/// MuJoCo's tri-state limit flags.
enum class Limited : u8 { Auto, Yes, No };

Result<Unit, std::string> limited(const XMLElement &element, const char *attribute, Limited &value) {
    const Option<std::string> read = text(element, attribute);
    if (!read) {
        return Ok(unit);
    }
    if (*read == "auto") {
        value = Limited::Auto;
    } else if (*read == "true") {
        value = Limited::Yes;
    } else if (*read == "false") {
        value = Limited::No;
    } else {
        return Err(describe(element) + " has a " + attribute + " that is not auto, true or false");
    }
    return Ok(unit);
}

Result<Unit, std::string> boolean(const XMLElement &element, const char *attribute, bool &value) {
    const Option<std::string> read = text(element, attribute);
    if (!read) {
        return Ok(unit);
    }
    if (*read != "true" && *read != "false") {
        return Err(describe(element) + " has a " + attribute + " that is not true or false");
    }
    value = *read == "true";
    return Ok(unit);
}

struct Compiler {
    bool degrees{true};
    std::string eulerseq{"xyz"};
    std::filesystem::path meshdir;
    std::filesystem::path texturedir;
    bool autolimits{true};
    enum class InertiaFromGeom : u8 { No, Yes, Auto } inertia_from_geom{InertiaFromGeom::Auto};

    f64 angle(f64 value) const { return degrees ? value * EIGEN_PI / 180.0 : value; }
};

Result<Unit, std::string> readCompiler(const XMLElement &element, const std::filesystem::path &directory,
                                       Compiler &compiler) {
    if (const Option<std::string> angle = text(element, "angle")) {
        if (*angle != "degree" && *angle != "radian") {
            return Err(describe(element) + " has an angle that is not degree or radian");
        }
        compiler.degrees = *angle == "degree";
    }
    if (const Option<std::string> sequence = text(element, "eulerseq")) {
        const bool valid = sequence->size() == 3 && std::all_of(sequence->begin(), sequence->end(), [](char axis) {
                               return std::strchr("xyzXYZ", axis) != nullptr;
                           });
        if (!valid) {
            return Err(describe(element) + " has an eulerseq that is not three of xyzXYZ");
        }
        compiler.eulerseq = *sequence;
    }
    if (const Option<std::string> assets = text(element, "assetdir")) {
        compiler.meshdir = compiler.texturedir = directory / *assets;
    }
    if (const Option<std::string> meshes = text(element, "meshdir")) {
        compiler.meshdir = directory / *meshes;
    }
    if (const Option<std::string> textures = text(element, "texturedir")) {
        compiler.texturedir = directory / *textures;
    }
    if (auto read = boolean(element, "autolimits", compiler.autolimits); !read) {
        return read;
    }
    if (const Option<std::string> from_geom = text(element, "inertiafromgeom")) {
        if (*from_geom == "true") {
            compiler.inertia_from_geom = Compiler::InertiaFromGeom::Yes;
        } else if (*from_geom == "false") {
            compiler.inertia_from_geom = Compiler::InertiaFromGeom::No;
        } else if (*from_geom == "auto") {
            compiler.inertia_from_geom = Compiler::InertiaFromGeom::Auto;
        } else {
            return Err(describe(element) + " has an inertiafromgeom that is not true, false or auto");
        }
    }
    if (text(element, "coordinate").value_or("local") != "local") {
        return Err(describe(element) + " uses global coordinates, which MuJoCo 2.3.3 removed");
    }
    for (const char *attribute : {"boundmass", "boundinertia", "settotalmass"}) {
        f64 value = 0.0;
        if (auto read = number(element, attribute, value); !read) {
            return read;
        }
        if (value > 0.0) {
            return Err(describe(element) + " sets " + attribute + ", which changes the inertias MuJoCo reads");
        }
    }
    bool balanced = false;
    if (auto read = boolean(element, "balanceinertia", balanced); !read || balanced) {
        return read ? Result<Unit, std::string>(Err(describe(element) + " balances inertias")) : read;
    }
    return Ok(unit);
}

/// The element's orientation from whichever of MuJoCo's alternatives it gives; none for none.
Result<Option<Eigen::Quaterniond>, std::string> orientation(const XMLElement &element, const Compiler &compiler) {
    const char *forms[] = {"quat", "axisangle", "euler", "xyaxes", "zaxis"};
    const char *given = nullptr;
    for (const char *form : forms) {
        if (element.Attribute(form) != nullptr) {
            if (given != nullptr) {
                return Err(describe(element) + " gives both " + given + " and " + form);
            }
            given = form;
        }
    }
    if (given == nullptr) {
        return Ok(Option<Eigen::Quaterniond>{});
    }
    const std::string form = given;
    const usize count = form == "quat" || form == "axisangle" ? 4 : form == "xyaxes" ? 6 : 3;
    auto parsed = list(element, given, count, count);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    const std::vector<f64> &v = *parsed.unwrap();
    const auto unit_vector = [&](Eigen::Vector3d vector) -> Result<Eigen::Vector3d, std::string> {
        if (vector.norm() < 1e-12) {
            return Err(describe(element) + " has a " + form + " with no direction");
        }
        return Ok(Eigen::Vector3d(vector.normalized()));
    };
    if (form == "quat") {
        Eigen::Quaterniond rotation(v[0], v[1], v[2], v[3]);
        if (rotation.norm() < 1e-12) {
            return Err(describe(element) + " has a quat of no length");
        }
        return Ok(Option<Eigen::Quaterniond>(rotation.normalized()));
    }
    if (form == "axisangle") {
        auto axis = unit_vector(Eigen::Vector3d(v[0], v[1], v[2]));
        if (!axis) {
            return Err(std::move(axis).unwrap_err());
        }
        return Ok(
            Option<Eigen::Quaterniond>(Eigen::Quaterniond(Eigen::AngleAxisd(compiler.angle(v[3]), axis.unwrap()))));
    }
    if (form == "euler") {
        // MuJoCo composes each turn after the ones before about the moved axes for a lowercase axis and before them
        // about the fixed axes for an uppercase one.
        Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
        for (usize i = 0; i < 3; ++i) {
            const char axis = compiler.eulerseq[i];
            const Eigen::Vector3d direction = Eigen::Vector3d::Unit(std::tolower(axis) - 'x');
            const Eigen::Quaterniond turn(Eigen::AngleAxisd(compiler.angle(v[i]), direction));
            rotation = std::islower(axis) != 0 ? rotation * turn : turn * rotation;
        }
        return Ok(Option<Eigen::Quaterniond>(rotation.normalized()));
    }
    if (form == "xyaxes") {
        auto x = unit_vector(Eigen::Vector3d(v[0], v[1], v[2]));
        if (!x) {
            return Err(std::move(x).unwrap_err());
        }
        Eigen::Vector3d y(v[3], v[4], v[5]);
        auto y_unit = unit_vector(y - x.unwrap() * x.unwrap().dot(y));
        if (!y_unit) {
            return Err(std::move(y_unit).unwrap_err());
        }
        Eigen::Matrix3d frame;
        frame << x.unwrap(), y_unit.unwrap(), x.unwrap().cross(y_unit.unwrap());
        return Ok(Option<Eigen::Quaterniond>(Eigen::Quaterniond(frame).normalized()));
    }
    auto z = unit_vector(Eigen::Vector3d(v[0], v[1], v[2]));
    if (!z) {
        return Err(std::move(z).unwrap_err());
    }
    return Ok(Option<Eigen::Quaterniond>(Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), z.unwrap())));
}

Result<Unit, std::string> readPose(const XMLElement &element, const Compiler &compiler, Model::Pose &pose) {
    if (auto read = fixedList<3>(element, "pos", pose.position); !read) {
        return read;
    }
    auto rotation = orientation(element, compiler);
    if (!rotation) {
        return Err(std::move(rotation).unwrap_err());
    }
    if (rotation.unwrap()) {
        pose.rotation = *rotation.unwrap();
    }
    return Ok(unit);
}

/// Fails for each attribute `element` gives of `unsupported`, which MuJoCo simulates and the engine does not.
Result<Unit, std::string> reject(const XMLElement &element, std::initializer_list<const char *> unsupported) {
    for (const char *attribute : unsupported) {
        if (element.Attribute(attribute) != nullptr) {
            return Err(describe(element) + " sets " + attribute + ", which the engine does not simulate");
        }
    }
    return Ok(unit);
}

// What a defaults class holds for each kind of element, applied as MuJoCo applies them: a class starts from its
// parent's, and an element from its class's, with each attribute it gives replacing the value (or the leading
// values of a list).

struct JointSpec {
    Model::JointType type{Model::JointType::Hinge};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d axis{Eigen::Vector3d::UnitZ()};
    Option<Eigen::Vector2d> range;
    Limited limit{Limited::Auto};
    f64 damping{0.0};
    f64 frictionloss{0.0};
    f64 armature{0.0};
    f64 stiffness{0.0};
    f64 springref{0.0};
    f64 ref{0.0};
};

Result<Unit, std::string> applyJoint(const XMLElement &element, JointSpec &spec) {
    if (const Option<std::string> type = text(element, "type")) {
        const std::array<std::pair<std::string_view, Model::JointType>, 4> types{{{"hinge", Model::JointType::Hinge},
                                                                                  {"slide", Model::JointType::Slide},
                                                                                  {"ball", Model::JointType::Ball},
                                                                                  {"free", Model::JointType::Free}}};
        const auto found =
            std::find_if(types.begin(), types.end(), [&](const auto &named) { return named.first == *type; });
        if (found == types.end()) {
            return Err(describe(element) + " has an unknown type " + *type);
        }
        spec.type = found->second;
    }
    if (auto rejected = reject(element, {"actuatorfrcrange", "actuatorgravcomp"}); !rejected) {
        return rejected;
    }
    for (auto read : {fixedList<3>(element, "pos", spec.position), fixedList<3>(element, "axis", spec.axis),
                      fixedList<2>(element, "range", spec.range), limited(element, "limited", spec.limit),
                      number(element, "damping", spec.damping), number(element, "frictionloss", spec.frictionloss),
                      number(element, "armature", spec.armature), number(element, "stiffness", spec.stiffness),
                      number(element, "springref", spec.springref), number(element, "ref", spec.ref)}) {
        if (!read) {
            return read;
        }
    }
    return Ok(unit);
}

struct GeomSpec {
    std::string type{"sphere"};
    std::array<f64, 3> size{0.0, 0.0, 0.0};
    Model::Pose pose;
    Option<Eigen::Matrix<f64, 6, 1>> fromto;
    u32 contype{1};
    u32 conaffinity{1};
    i32 condim{3};
    i32 group{0};
    i32 priority{0};
    std::array<f64, 3> friction{1.0, 0.005, 0.0001};
    bool soft{false};
    std::array<f64, 2> solref{0.02, 1.0};
    std::array<f64, 5> solimp{0.9, 0.95, 0.001, 0.5, 2.0};
    Option<f64> mass;
    f64 density{1000.0};
    Eigen::Vector4d rgba{0.5, 0.5, 0.5, 1.0};
    Option<std::string> material;
    Option<std::string> mesh;
};

Result<Unit, std::string> applyGeom(const XMLElement &element, const Compiler &compiler, GeomSpec &spec) {
    if (const Option<std::string> type = text(element, "type")) {
        spec.type = *type;
    }
    if (auto rejected = reject(element, {"hfield", "fitscale", "shellinertia"}); !rejected) {
        return rejected;
    }
    for (auto read : {leading(element, "size", spec.size), readPose(element, compiler, spec.pose),
                      fixedList<6>(element, "fromto", spec.fromto), bits(element, "contype", spec.contype),
                      bits(element, "conaffinity", spec.conaffinity), integer(element, "condim", spec.condim),
                      integer(element, "group", spec.group), integer(element, "priority", spec.priority),
                      leading(element, "friction", spec.friction), leading(element, "solref", spec.solref),
                      leading(element, "solimp", spec.solimp), number(element, "mass", spec.mass),
                      number(element, "density", spec.density), fixedList<4>(element, "rgba", spec.rgba)}) {
        if (!read) {
            return read;
        }
    }
    if (element.Attribute("solref") != nullptr || element.Attribute("solimp") != nullptr) {
        spec.soft = true;
    }
    if (const Option<std::string> material = text(element, "material")) {
        spec.material = *material;
    }
    if (const Option<std::string> mesh = text(element, "mesh")) {
        spec.mesh = *mesh;
    }
    return Ok(unit);
}

struct SiteSpec {
    Model::Pose pose;
};

struct ActuatorSpec {
    f64 gain{1.0};
    Eigen::Vector3d bias{Eigen::Vector3d::Zero()};
    std::array<f64, 6> gear{1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    Option<Eigen::Vector2d> control_range;
    Option<Eigen::Vector2d> force_range;
    Limited control_limited{Limited::Auto};
    Limited force_limited{Limited::Auto};
};

/// An actuator element of `kind` (motor, position, velocity or general) applied as MuJoCo's shortcuts set its
/// general gain and bias: each gain the shortcut reads defaults to what the spec already implies.
Result<Unit, std::string> applyActuator(const XMLElement &element, const std::string &kind, ActuatorSpec &spec) {
    if (auto rejected = reject(element, {"tendon", "site", "body", "jointinparent", "cranksite", "slidersite",
                                         "refsite", "actrange", "actlimited", "dynprm", "dampratio", "inheritrange"});
        !rejected) {
        return rejected;
    }
    for (auto read :
         {leading(element, "gear", spec.gear), fixedList<2>(element, "ctrlrange", spec.control_range),
          fixedList<2>(element, "forcerange", spec.force_range), limited(element, "ctrllimited", spec.control_limited),
          limited(element, "forcelimited", spec.force_limited)}) {
        if (!read) {
            return read;
        }
    }
    if (kind == "motor") {
        spec.gain = 1.0;
        spec.bias.setZero();
    } else if (kind == "position") {
        f64 kp = spec.gain;
        f64 kv = -spec.bias[2];
        f64 timeconst = 0.0;
        for (auto read :
             {number(element, "kp", kp), number(element, "kv", kv), number(element, "timeconst", timeconst)}) {
            if (!read) {
                return read;
            }
        }
        if (timeconst > 0.0) {
            return Err(describe(element) + " filters its control, an actuator dynamics the engine does not simulate");
        }
        spec.gain = kp;
        spec.bias = Eigen::Vector3d(0.0, -kp, -kv);
    } else if (kind == "velocity") {
        f64 kv = spec.gain;
        if (auto read = number(element, "kv", kv); !read) {
            return read;
        }
        spec.gain = kv;
        spec.bias = Eigen::Vector3d(0.0, 0.0, -kv);
    } else if (kind == "general") {
        if (text(element, "dyntype").value_or("none") != "none") {
            return Err(describe(element) + " has actuator dynamics, which the engine does not simulate");
        }
        if (text(element, "gaintype").value_or("fixed") != "fixed") {
            return Err(describe(element) + " has a gain that is not fixed, which the engine does not simulate");
        }
        const std::string biastype = text(element, "biastype").value_or("none");
        if (biastype != "none" && biastype != "affine") {
            return Err(describe(element) + " has a bias that is not affine, which the engine does not simulate");
        }
        std::array<f64, 10> gain{spec.gain};
        std::array<f64, 10> bias{spec.bias[0], spec.bias[1], spec.bias[2]};
        for (auto read : {leading(element, "gainprm", gain), leading(element, "biasprm", bias)}) {
            if (!read) {
                return read;
            }
        }
        spec.gain = gain[0];
        spec.bias = biastype == "affine" ? Eigen::Vector3d(bias[0], bias[1], bias[2]) : Eigen::Vector3d::Zero();
    } else {
        return Err(describe(element) + " is an actuator the engine does not simulate");
    }
    return Ok(unit);
}

struct MeshSpec {
    Eigen::Vector3d scale{Eigen::Vector3d::Ones()};
};

struct MaterialSpec {
    Eigen::Vector4d rgba{Eigen::Vector4d::Ones()};
    Option<std::string> texture;
};

struct EqualitySpec {
    bool active{true};
    bool soft{false};
    std::array<f64, 2> solref{0.02, 1.0};
    std::array<f64, 5> solimp{0.9, 0.95, 0.001, 0.5, 2.0};
};

Result<Unit, std::string> applyEquality(const XMLElement &element, EqualitySpec &spec) {
    for (auto read : {boolean(element, "active", spec.active), leading(element, "solref", spec.solref),
                      leading(element, "solimp", spec.solimp)}) {
        if (!read) {
            return read;
        }
    }
    if (element.Attribute("solref") != nullptr || element.Attribute("solimp") != nullptr) {
        spec.soft = true;
    }
    return Ok(unit);
}

struct TendonSpec {
    Option<Eigen::Vector2d> range;
    Limited limit{Limited::Auto};
    f64 stiffness{0.0};
    f64 damping{0.0};
    f64 frictionloss{0.0};
    /// MuJoCo's -1 -1 is the tendon's length at the joints' spring references.
    std::array<f64, 2> springlength{-1.0, -1.0};
    bool soft{false};
    std::array<f64, 2> solref{0.02, 1.0};
    std::array<f64, 5> solimp{0.9, 0.95, 0.001, 0.5, 2.0};
};

Result<Unit, std::string> applyTendon(const XMLElement &element, TendonSpec &spec) {
    if (auto rejected = reject(element, {"solreffriction", "solimpfriction", "actuatorfrcrange", "actuatorfrclimited"});
        !rejected) {
        return rejected;
    }
    f64 margin = 0.0;
    f64 armature = 0.0;
    for (auto read : {fixedList<2>(element, "range", spec.range), limited(element, "limited", spec.limit),
                      number(element, "stiffness", spec.stiffness), number(element, "damping", spec.damping),
                      number(element, "frictionloss", spec.frictionloss), leading(element, "solreflimit", spec.solref),
                      leading(element, "solimplimit", spec.solimp), number(element, "margin", margin),
                      number(element, "armature", armature)}) {
        if (!read) {
            return read;
        }
    }
    if (margin != 0.0 || armature != 0.0) {
        return Err(describe(element) + " has a limit margin or an armature, which the engine's tendons do not have");
    }
    auto length = list(element, "springlength", 1, 2);
    if (!length) {
        return Err(std::move(length).unwrap_err());
    }
    if (const Option<std::vector<f64>> &given = length.unwrap()) {
        spec.springlength = {given->front(), given->back()};
    }
    if (element.Attribute("solreflimit") != nullptr || element.Attribute("solimplimit") != nullptr) {
        spec.soft = true;
    }
    return Ok(unit);
}

struct DefaultClass {
    JointSpec joint;
    GeomSpec geom;
    SiteSpec site;
    ActuatorSpec actuator;
    MeshSpec mesh;
    MaterialSpec material;
    EqualitySpec equality;
    TendonSpec tendon;
};

const std::set<std::string> &actuatorKinds() {
    static const std::set<std::string> kinds{"motor",  "position", "velocity", "general",  "intvelocity",
                                             "damper", "cylinder", "muscle",   "adhesion", "plugin"};
    return kinds;
}

class Reader {
public:
    Reader(const std::filesystem::path &path) : directory_(path.parent_path()) {
        model_.path = path;
        model_.sources.push_back(path);
    }

    Result<MjcfModel, std::string> read() && {
        const std::filesystem::path &path = model_.path;
        if (document_.LoadFile(path.string().c_str()) != tinyxml2::XML_SUCCESS) {
            return Err("cannot read MJCF " + path.string() + ": " + document_.ErrorStr());
        }
        XMLElement *root = document_.RootElement();
        if (root == nullptr || std::string(root->Name()) != "mujoco") {
            return Err("MJCF " + path.string() + " is not a <mujoco>");
        }
        const auto fail = [&](const std::string &message) -> Result<MjcfModel, std::string> {
            return Err("MJCF " + path.string() + ": " + message);
        };
        if (auto expanded = expand(*root, 0); !expanded) {
            return fail(expanded.unwrap_err());
        }
        model_.name = text(*root, "model").value_or("MuJoCo Model");
        compiler_.meshdir = compiler_.texturedir = directory_;
        for (const XMLElement *element = root->FirstChildElement("compiler"); element != nullptr;
             element = element->NextSiblingElement("compiler")) {
            if (auto read = readCompiler(*element, directory_, compiler_); !read) {
                return fail(read.unwrap_err());
            }
        }
        for (const XMLElement *element = root->FirstChildElement("option"); element != nullptr;
             element = element->NextSiblingElement("option")) {
            if (auto read = number(*element, "impratio", impratio_); !read) {
                return fail(read.unwrap_err());
            }
            if (!(impratio_ > 0.0)) {
                return fail(describe(*element) + " has an impratio that is not positive");
            }
        }
        classes_.emplace("main", DefaultClass{});
        for (const XMLElement *element = root->FirstChildElement("default"); element != nullptr;
             element = element->NextSiblingElement("default")) {
            if (auto read = defaults(*element, classes_.at("main"), true); !read) {
                return fail(read.unwrap_err());
            }
        }
        for (const XMLElement *element = root->FirstChildElement("asset"); element != nullptr;
             element = element->NextSiblingElement("asset")) {
            if (auto read = assets(*element); !read) {
                return fail(read.unwrap_err());
            }
        }
        model_.bodies.push_back(Model::Body{"world", none, {}, none, false, {}, {}, {}});
        body_names_.insert("world");
        for (const XMLElement *element = root->FirstChildElement("worldbody"); element != nullptr;
             element = element->NextSiblingElement("worldbody")) {
            if (auto read = contents(*element, 0, "main"); !read) {
                return fail(read.unwrap_err());
            }
        }
        for (const XMLElement *element = root->FirstChildElement("actuator"); element != nullptr;
             element = element->NextSiblingElement("actuator")) {
            if (auto read = actuators(*element); !read) {
                return fail(read.unwrap_err());
            }
        }
        // Tendons first, as tendon equalities name them.
        for (const XMLElement *element = root->FirstChildElement("tendon"); element != nullptr;
             element = element->NextSiblingElement("tendon")) {
            if (auto read = tendons(*element); !read) {
                return fail(read.unwrap_err());
            }
        }
        for (const XMLElement *element = root->FirstChildElement("equality"); element != nullptr;
             element = element->NextSiblingElement("equality")) {
            if (auto read = equalities(*element); !read) {
                return fail(read.unwrap_err());
            }
        }
        for (const char *section : {"contact", "deformable"}) {
            for (const XMLElement *element = root->FirstChildElement(section); element != nullptr;
                 element = element->NextSiblingElement(section)) {
                if (element->FirstChildElement() != nullptr) {
                    return fail(describe(*element->FirstChildElement()) + " in <" + section +
                                "> is not something the engine simulates");
                }
            }
        }
        if (root->FirstChildElement("extension") != nullptr) {
            return fail("its plugins are not something the engine simulates");
        }
        return Ok(std::move(model_));
    }

private:
    /// Replaces each `<include>` under `element` by the children of the `<mujoco>` the file holds, as MuJoCo does;
    /// files are relative to the model's directory, and none is included twice.
    Result<Unit, std::string> expand(XMLElement &element, usize depth) {
        if (depth > 32) {
            return Err(std::string("its includes nest deeper than 32"));
        }
        for (XMLElement *child = element.FirstChildElement(); child != nullptr;) {
            if (std::string(child->Name()) != "include") {
                if (auto expanded = expand(*child, depth); !expanded) {
                    return expanded;
                }
                child = child->NextSiblingElement();
                continue;
            }
            const Option<std::string> file = text(*child, "file");
            if (!file) {
                return Err(describe(*child) + " has no file");
            }
            const std::filesystem::path included = (directory_ / *file).lexically_normal();
            if (std::find(model_.sources.begin(), model_.sources.end(), included) != model_.sources.end()) {
                return Err(included.string() + " is included twice");
            }
            model_.sources.push_back(included);
            XMLDocument document;
            if (document.LoadFile(included.string().c_str()) != tinyxml2::XML_SUCCESS) {
                return Err("cannot read included " + included.string() + ": " + document.ErrorStr());
            }
            const XMLElement *root = document.RootElement();
            if (root == nullptr || std::string(root->Name()) != "mujoco") {
                return Err("included " + included.string() + " is not a <mujoco>");
            }
            XMLNode *after = child;
            for (const XMLNode *node = root->FirstChild(); node != nullptr; node = node->NextSibling()) {
                after = element.InsertAfterChild(after, node->DeepClone(&document_));
            }
            XMLElement *next = child->NextSiblingElement();
            element.DeleteChild(child);
            child = next;
        }
        return Ok(unit);
    }

    /// A `<default>` and the classes nested in it, each inheriting its parent's settings once they are all applied.
    Result<Unit, std::string> defaults(const XMLElement &element, const DefaultClass &parent, bool top) {
        const Option<std::string> named = text(element, "class");
        if (!top && !named) {
            return Err(describe(element) + " nested in another has no class");
        }
        const std::string name = named.value_or("main");
        DefaultClass merged = parent;
        for (const XMLElement *child = element.FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement()) {
            const std::string kind = child->Name();
            Result<Unit, std::string> applied = Ok(unit);
            if (kind == "joint") {
                applied = applyJoint(*child, merged.joint);
            } else if (kind == "geom") {
                applied = applyGeom(*child, compiler_, merged.geom);
            } else if (kind == "site") {
                applied = readPose(*child, compiler_, merged.site.pose);
            } else if (actuatorKinds().count(kind) != 0) {
                applied = applyActuator(*child, kind, merged.actuator);
            } else if (kind == "mesh") {
                applied = fixedList<3>(*child, "scale", merged.mesh.scale);
            } else if (kind == "material") {
                applied = fixedList<4>(*child, "rgba", merged.material.rgba);
                if (const Option<std::string> texture = text(*child, "texture")) {
                    merged.material.texture = *texture;
                }
            } else if (kind == "equality") {
                applied = applyEquality(*child, merged.equality);
            } else if (kind == "tendon") {
                applied = applyTendon(*child, merged.tendon);
            }
            if (!applied) {
                return applied;
            }
        }
        if (top && name == "main") {
            classes_.at("main") = merged;
        } else if (!classes_.emplace(name, merged).second) {
            return Err("defaults class " + name + " is defined twice");
        }
        for (const XMLElement *child = element.FirstChildElement("default"); child != nullptr;
             child = child->NextSiblingElement("default")) {
            if (auto nested = defaults(*child, classes_.at(name), false); !nested) {
                return nested;
            }
        }
        return Ok(unit);
    }

    /// The class an element uses: its own `class`, else the nearest enclosing `childclass`.
    Result<const DefaultClass *, std::string> settings(const XMLElement &element, const std::string &childclass) const {
        const std::string name = text(element, "class").value_or(childclass);
        const auto found = classes_.find(name);
        if (found == classes_.end()) {
            return Err(describe(element) + " uses defaults class " + name + ", which is not defined");
        }
        return Ok(&found->second);
    }

    Result<Unit, std::string> assets(const XMLElement &element) {
        for (const XMLElement *child = element.FirstChildElement("texture"); child != nullptr;
             child = child->NextSiblingElement("texture")) {
            const Option<std::string> name = text(*child, "name");
            const Option<std::string> file = text(*child, "file");
            if (name && file && text(*child, "type").value_or("cube") == "2d") {
                textures_.emplace(*name, (compiler_.texturedir / *file).lexically_normal());
            }
        }
        for (const XMLElement *child = element.FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement()) {
            const std::string kind = child->Name();
            if (kind == "mesh") {
                auto used = settings(*child, "main");
                if (!used) {
                    return Err(std::move(used).unwrap_err());
                }
                if (auto rejected = reject(
                        *child, {"vertex", "face", "normal", "texcoord", "refpos", "refquat", "builtin", "params"});
                    !rejected) {
                    return rejected;
                }
                const Option<std::string> file = text(*child, "file");
                if (!file) {
                    return Err(describe(*child) + " has no file");
                }
                Model::MeshAsset mesh;
                mesh.file = (compiler_.meshdir / *file).lexically_normal();
                mesh.name = text(*child, "name").value_or(std::filesystem::path(*file).stem().string());
                mesh.scale = used.unwrap()->mesh.scale;
                if (auto read = fixedList<3>(*child, "scale", mesh.scale); !read) {
                    return read;
                }
                if (!meshes_.emplace(mesh.name, model_.meshes.size()).second) {
                    return Err("mesh " + mesh.name + " is defined twice");
                }
                model_.meshes.push_back(std::move(mesh));
            } else if (kind == "material") {
                auto used = settings(*child, "main");
                if (!used) {
                    return Err(std::move(used).unwrap_err());
                }
                const Option<std::string> name = text(*child, "name");
                if (!name) {
                    return Err(describe(*child) + " has no name");
                }
                MaterialSpec spec = used.unwrap()->material;
                if (auto read = fixedList<4>(*child, "rgba", spec.rgba); !read) {
                    return read;
                }
                if (const Option<std::string> texture = text(*child, "texture")) {
                    spec.texture = *texture;
                }
                Model::Material material{*name, spec.rgba, none};
                if (spec.texture) {
                    if (const auto found = textures_.find(*spec.texture); found != textures_.end()) {
                        material.texture = found->second;
                    }
                }
                if (!materials_.emplace(material.name, model_.materials.size()).second) {
                    return Err("material " + material.name + " is defined twice");
                }
                model_.materials.push_back(std::move(material));
            } else if (kind == "hfield" || kind == "skin") {
                return Err(describe(*child) + " is not something the engine simulates");
            }
        }
        return Ok(unit);
    }

    /// What a body (or the world) holds: its inertial, joints, geoms, sites and child bodies.
    Result<Unit, std::string> contents(const XMLElement &element, usize index, const std::string &childclass) {
        bool inertial_given = false;
        for (const XMLElement *child = element.FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement()) {
            const std::string kind = child->Name();
            Result<Unit, std::string> read = Ok(unit);
            if (kind == "inertial") {
                if (index == 0) {
                    return Err(describe(*child) + " is in the world body");
                }
                inertial_given = true;
                read = inertial(*child, model_.bodies[index]);
            } else if (kind == "joint" || kind == "freejoint") {
                if (index == 0) {
                    return Err(describe(*child) + " is in the world body");
                }
                read = joint(*child, kind == "freejoint", index, childclass);
            } else if (kind == "geom") {
                read = geom(*child, index, childclass);
            } else if (kind == "site") {
                read = site(*child, index, childclass);
            } else if (kind == "body") {
                read = body(*child, index, childclass);
            } else if (kind != "camera" && kind != "light") {
                return Err(describe(*child) + " is not something the engine reads in a body");
            }
            if (!read) {
                return read;
            }
        }
        if (index != 0) {
            Model::Body &body = model_.bodies[index];
            const bool from_geoms = compiler_.inertia_from_geom == Compiler::InertiaFromGeom::Yes ||
                                    (compiler_.inertia_from_geom == Compiler::InertiaFromGeom::Auto && !inertial_given);
            if (from_geoms) {
                body.inertial = none;
                body.inertia_from_geoms = true;
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> body(const XMLElement &element, usize parent, const std::string &enclosing) {
        if (auto rejected = reject(element, {"mocap"}); !rejected) {
            return rejected;
        }
        f64 gravcomp = 0.0;
        if (auto read = number(element, "gravcomp", gravcomp); !read || gravcomp != 0.0) {
            return read ? Result<Unit, std::string>(
                              Err(describe(element) + " compensates gravity, which the engine does not simulate"))
                        : read;
        }
        const usize index = model_.bodies.size();
        Model::Body body;
        body.name = text(element, "name").value_or("body" + std::to_string(index));
        body.parent = parent;
        if (auto read = readPose(element, compiler_, body.pose); !read) {
            return read;
        }
        if (!body_names_.insert(body.name).second) {
            return Err("body " + body.name + " is named as another");
        }
        model_.bodies.push_back(std::move(body));
        const std::string childclass = text(element, "childclass").value_or(enclosing);
        if (classes_.count(childclass) == 0) {
            return Err(describe(element) + " has childclass " + childclass + ", which is not defined");
        }
        return contents(element, index, childclass);
    }

    Result<Unit, std::string> inertial(const XMLElement &element, Model::Body &body) {
        Model::Pose frame;
        f64 mass = 0.0;
        Option<Eigen::Vector3d> diagonal;
        Option<Eigen::Matrix<f64, 6, 1>> full;
        for (auto read : {readPose(element, compiler_, frame), number(element, "mass", mass),
                          fixedList<3>(element, "diaginertia", diagonal), fixedList<6>(element, "fullinertia", full)}) {
            if (!read) {
                return read;
            }
        }
        if (diagonal.has_value() == full.has_value()) {
            return Err(describe(element) + " needs one of diaginertia and fullinertia");
        }
        Eigen::Matrix3d moments;
        if (diagonal) {
            moments = diagonal->asDiagonal();
        } else {
            const Eigen::Matrix<f64, 6, 1> &f = *full;
            moments << f[0], f[3], f[4], f[3], f[1], f[5], f[4], f[5], f[2];
        }
        if (!(mass >= 0.0) || Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(moments).eigenvalues().minCoeff() < 0.0) {
            return Err(describe(element) + " has a negative mass or an inertia that is not positive semidefinite");
        }
        const Eigen::Matrix3d rotation = frame.rotation.toRotationMatrix();
        body.inertial = Model::Inertial{mass, frame.position, rotation * moments * rotation.transpose()};
        return Ok(unit);
    }

    Result<Unit, std::string> joint(const XMLElement &element, bool free, usize index, const std::string &childclass) {
        JointSpec spec;
        if (free) {
            spec.type = Model::JointType::Free;
        } else {
            auto used = settings(element, childclass);
            if (!used) {
                return Err(std::move(used).unwrap_err());
            }
            spec = used.unwrap()->joint;
            if (auto applied = applyJoint(element, spec); !applied) {
                return applied;
            }
        }
        Model::Body &body = model_.bodies[index];
        Model::Joint joint;
        joint.name = text(element, "name").value_or(std::string());
        joint.type = spec.type;
        const bool angular = spec.type == Model::JointType::Hinge || spec.type == Model::JointType::Ball;
        const auto angle = [&](f64 value) { return angular ? compiler_.angle(value) : value; };
        if (spec.ref != 0.0) {
            return Err(describe(element) + " has a reference position, which the engine's joints do not have");
        }
        if (spec.type != Model::JointType::Free) {
            joint.position = spec.position;
        }
        if (spec.type == Model::JointType::Hinge || spec.type == Model::JointType::Slide) {
            if (spec.axis.norm() < 1e-12) {
                return Err(describe(element) + " has an axis of no length");
            }
            joint.axis = spec.axis.normalized();
        }
        const bool limit = spec.limit == Limited::Yes ||
                           (spec.limit == Limited::Auto && compiler_.autolimits && spec.range.has_value());
        if (limit) {
            if (!spec.range || (*spec.range)[0] > (*spec.range)[1]) {
                return Err(describe(element) + " is limited without an ordered range");
            }
            if (spec.type == Model::JointType::Ball || spec.type == Model::JointType::Free) {
                return Err(describe(element) + " limits a ball or free joint, which the engine does not simulate");
            }
            joint.range = physics::Interval{angle((*spec.range)[0]), angle((*spec.range)[1])};
        }
        joint.damping = spec.damping;
        joint.frictionloss = spec.frictionloss;
        joint.armature = spec.armature;
        joint.stiffness = spec.stiffness;
        joint.springref = angle(spec.springref);
        for (const f64 value : {joint.damping, joint.frictionloss, joint.armature, joint.stiffness}) {
            if (value < 0.0) {
                return Err(describe(element) + " has a negative damping, friction loss, armature or stiffness");
            }
        }
        if (joint.type == Model::JointType::Free && (!body.joints.empty() || *body.parent != 0)) {
            return Err(describe(element) + " frees a body that is not a child of the world, or one with other joints");
        }
        const usize count = body.joints.size();
        if (joint.name.empty()) {
            joint.name = body.name + (count == 0 ? "_joint" : "_joint" + std::to_string(count));
        }
        if (!joint_names_.insert(joint.name).second) {
            return Err("joint " + joint.name + " is named as another");
        }
        body.joints.push_back(std::move(joint));
        return Ok(unit);
    }

    Result<Unit, std::string> geom(const XMLElement &element, usize index, const std::string &childclass) {
        auto used = settings(element, childclass);
        if (!used) {
            return Err(std::move(used).unwrap_err());
        }
        GeomSpec spec = used.unwrap()->geom;
        if (auto applied = applyGeom(element, compiler_, spec); !applied) {
            return applied;
        }
        Model::Geom geom;
        geom.name = text(element, "name").value_or(std::string());
        geom.pose = spec.pose;
        geom.contype = spec.contype;
        geom.conaffinity = spec.conaffinity;
        geom.condim = spec.condim;
        geom.group = spec.group;
        geom.priority = spec.priority;
        geom.friction = Eigen::Vector3d(spec.friction[0], spec.friction[1], spec.friction[2]);
        if (spec.soft) {
            const physics::SoftConstraint softness{spec.solref, spec.solimp, impratio_};
            if (!softness.validReference()) {
                return Err(describe(element) + " has a solref neither positive (timeconst, dampratio) nor negative "
                                               "(-stiffness, -damping)");
            }
            if (!softness.validImpedance()) {
                return Err(describe(element) + " has a solimp outside MuJoCo's ranges");
            }
            geom.softness = softness;
        }
        geom.mass = spec.mass;
        geom.density = spec.density;
        geom.rgba = spec.rgba;
        if (geom.condim != 1 && geom.condim != 3 && geom.condim != 4 && geom.condim != 6) {
            return Err(describe(element) + " has a condim that is not 1, 3, 4 or 6");
        }
        if ((geom.friction.array() < 0.0).any() || (geom.mass && *geom.mass < 0.0) || geom.density < 0.0) {
            return Err(describe(element) + " has a negative friction, mass or density");
        }
        if (spec.material) {
            const auto found = materials_.find(*spec.material);
            if (found == materials_.end()) {
                return Err(describe(element) + " uses material " + *spec.material + ", which is not defined");
            }
            geom.material = found->second;
            if (geom.rgba == Eigen::Vector4d(0.5, 0.5, 0.5, 1.0)) {
                geom.rgba = model_.materials[found->second].rgba;
            }
        }
        // MuJoCo's `fromto` places a capsule, cylinder or box between two points, its z axis along them.
        Option<f64> half_length;
        if (spec.fromto) {
            if (spec.type != "capsule" && spec.type != "cylinder" && spec.type != "box") {
                return Err(describe(element) + " places a " + spec.type + " by fromto");
            }
            const Eigen::Vector3d from = spec.fromto->head<3>();
            const Eigen::Vector3d to = spec.fromto->tail<3>();
            if ((to - from).norm() < 1e-12) {
                return Err(describe(element) + " has a fromto of no length");
            }
            geom.pose.position = 0.5 * (from + to);
            geom.pose.rotation = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), to - from);
            half_length = 0.5 * (to - from).norm();
        }
        const std::array<f64, 3> &size = spec.size;
        const auto positive = [&](usize count) -> Result<Unit, std::string> {
            for (usize i = 0; i < count; ++i) {
                if (!(size[i] > 0.0)) {
                    return Err(describe(element) + " needs a positive size for a " + spec.type);
                }
            }
            return Ok(unit);
        };
        if (spec.mesh && spec.type != "mesh") {
            return Err(describe(element) + " fits a " + spec.type + " to a mesh, which the engine does not do");
        }
        if (spec.type == "sphere") {
            if (auto checked = positive(1); !checked) {
                return checked;
            }
            geom.shape = Model::Sphere{size[0]};
        } else if (spec.type == "capsule" || spec.type == "cylinder") {
            if (auto checked = positive(half_length ? 1 : 2); !checked) {
                return checked;
            }
            const f64 half = half_length.value_or(size[1]);
            geom.shape = spec.type == "capsule" ? Model::Shape(Model::Capsule{size[0], half})
                                                : Model::Shape(Model::Cylinder{size[0], half});
        } else if (spec.type == "box") {
            if (auto checked = positive(half_length ? 2 : 3); !checked) {
                return checked;
            }
            geom.shape = Model::Box{Eigen::Vector3d(size[0], size[1], half_length.value_or(size[2]))};
        } else if (spec.type == "plane") {
            if (index != 0) {
                return Err(describe(element) + " is a plane on a body, which only the world may hold");
            }
            geom.shape = Model::Plane{};
        } else if (spec.type == "mesh") {
            if (!spec.mesh) {
                return Err(describe(element) + " is a mesh naming no mesh");
            }
            const auto found = meshes_.find(*spec.mesh);
            if (found == meshes_.end()) {
                return Err(describe(element) + " uses mesh " + *spec.mesh + ", which is not defined");
            }
            geom.shape = Model::Mesh{found->second};
        } else {
            return Err(describe(element) + " is a " + spec.type + ", which the engine does not simulate");
        }
        if (!geom.name.empty() && !geom_names_.insert(geom.name).second) {
            return Err("geom " + geom.name + " is named as another");
        }
        model_.bodies[index].geoms.push_back(std::move(geom));
        return Ok(unit);
    }

    Result<Unit, std::string> site(const XMLElement &element, usize index, const std::string &childclass) {
        auto used = settings(element, childclass);
        if (!used) {
            return Err(std::move(used).unwrap_err());
        }
        Model::Site site{text(element, "name").value_or(std::string()), used.unwrap()->site.pose};
        if (auto read = readPose(element, compiler_, site.pose); !read) {
            return read;
        }
        if (!site.name.empty() && !site_names_.insert(site.name).second) {
            return Err("site " + site.name + " is named as another");
        }
        model_.bodies[index].sites.push_back(std::move(site));
        return Ok(unit);
    }

    Result<Unit, std::string> actuators(const XMLElement &element) {
        std::set<std::string> names;
        for (const XMLElement *child = element.FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement()) {
            const std::string kind = child->Name();
            auto used = settings(*child, "main");
            if (!used) {
                return Err(std::move(used).unwrap_err());
            }
            ActuatorSpec spec = used.unwrap()->actuator;
            if (auto applied = applyActuator(*child, kind, spec); !applied) {
                return applied;
            }
            const Option<std::string> joint = text(*child, "joint");
            if (!joint) {
                return Err(describe(*child) + " drives no joint, which is the only transmission the engine has");
            }
            if (joint_names_.count(*joint) == 0) {
                return Err(describe(*child) + " drives joint " + *joint + ", which is not defined");
            }
            Model::Actuator actuator;
            actuator.name = text(*child, "name").value_or(*joint);
            actuator.joint = *joint;
            actuator.gear = spec.gear[0];
            actuator.gain = spec.gain;
            actuator.bias = spec.bias;
            const auto range = [&](Limited limit, const Option<Eigen::Vector2d> &given,
                                   const char *what) -> Result<Option<physics::Interval>, std::string> {
                const bool on =
                    limit == Limited::Yes || (limit == Limited::Auto && compiler_.autolimits && given.has_value());
                if (!on) {
                    return Ok(Option<physics::Interval>{});
                }
                if (!given || (*given)[0] > (*given)[1]) {
                    return Err(describe(*child) + " limits its " + what + " without an ordered range");
                }
                return Ok(Option<physics::Interval>(physics::Interval{(*given)[0], (*given)[1]}));
            };
            auto control = range(spec.control_limited, spec.control_range, "control");
            auto force = range(spec.force_limited, spec.force_range, "force");
            if (!control || !force) {
                return Err(control ? force.unwrap_err() : control.unwrap_err());
            }
            actuator.control_range = control.unwrap();
            actuator.force_range = force.unwrap();
            if (!names.insert(actuator.name).second) {
                return Err("actuator " + actuator.name + " is named as another");
            }
            model_.actuators.push_back(std::move(actuator));
        }
        return Ok(unit);
    }

    /// The hinge or slide joint named `name`, none for another or none.
    const Model::Joint *scalarJoint(const std::string &name) const {
        for (const Model::Body &body : model_.bodies) {
            for (const Model::Joint &joint : body.joints) {
                if (joint.name == name) {
                    const bool scalar = joint.type == Model::JointType::Hinge || joint.type == Model::JointType::Slide;
                    return scalar ? &joint : nullptr;
                }
            }
        }
        return nullptr;
    }

    Result<Option<physics::SoftConstraint>, std::string> softness(const XMLElement &element, bool soft,
                                                                  const std::array<f64, 2> &solref,
                                                                  const std::array<f64, 5> &solimp) const {
        if (!soft) {
            return Ok(Option<physics::SoftConstraint>{});
        }
        const physics::SoftConstraint softness{solref, solimp, impratio_};
        if (!softness.validReference()) {
            return Err(describe(element) + " has a solref neither positive (timeconst, dampratio) nor negative "
                                           "(-stiffness, -damping)");
        }
        if (!softness.validImpedance()) {
            return Err(describe(element) + " has a solimp outside MuJoCo's ranges");
        }
        return Ok(Option<physics::SoftConstraint>(softness));
    }

    Result<Unit, std::string> tendons(const XMLElement &element) {
        for (const XMLElement *child = element.FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement()) {
            if (std::string(child->Name()) != "fixed") {
                return Err(describe(*child) + " is not a fixed tendon, the only kind the engine simulates");
            }
            auto used = settings(*child, "main");
            if (!used) {
                return Err(std::move(used).unwrap_err());
            }
            TendonSpec spec = used.unwrap()->tendon;
            if (auto applied = applyTendon(*child, spec); !applied) {
                return applied;
            }
            Model::Tendon tendon;
            tendon.name = text(*child, "name").value_or("tendon" + std::to_string(model_.tendons.size()));
            f64 rest = 0.0;
            for (const XMLElement *term = child->FirstChildElement(); term != nullptr;
                 term = term->NextSiblingElement()) {
                const Option<std::string> joint = text(*term, "joint");
                f64 coefficient = 0.0;
                if (std::string(term->Name()) != "joint" || !joint || term->Attribute("coef") == nullptr) {
                    return Err(describe(*term) + " in a fixed tendon is not a <joint> with a joint and a coef");
                }
                if (auto read = number(*term, "coef", coefficient); !read) {
                    return read;
                }
                const Model::Joint *found = scalarJoint(*joint);
                if (found == nullptr) {
                    return Err(describe(*term) + " names " + *joint + ", which is no hinge or slide joint");
                }
                rest += coefficient * found->springref;
                tendon.joints.emplace_back(*joint, coefficient);
            }
            if (tendon.joints.empty()) {
                return Err(describe(*child) + " couples no joints");
            }
            const bool limit = spec.limit == Limited::Yes ||
                               (spec.limit == Limited::Auto && compiler_.autolimits && spec.range.has_value());
            if (limit) {
                if (!spec.range || (*spec.range)[0] > (*spec.range)[1]) {
                    return Err(describe(*child) + " is limited without an ordered range");
                }
                tendon.range = physics::Interval{(*spec.range)[0], (*spec.range)[1]};
            }
            const bool at_rest = spec.springlength[0] == -1.0 && spec.springlength[1] == -1.0;
            tendon.spring =
                at_rest ? physics::Interval{rest, rest} : physics::Interval{spec.springlength[0], spec.springlength[1]};
            tendon.stiffness = spec.stiffness;
            tendon.damping = spec.damping;
            tendon.frictionloss = spec.frictionloss;
            if (tendon.spring.lower > tendon.spring.upper || tendon.stiffness < 0.0 || tendon.damping < 0.0 ||
                tendon.frictionloss < 0.0) {
                return Err(describe(*child) + " has an unordered spring length or a negative stiffness, damping or "
                                              "friction loss");
            }
            auto soft = softness(*child, spec.soft, spec.solref, spec.solimp);
            if (!soft) {
                return Err(std::move(soft).unwrap_err());
            }
            tendon.softness = soft.unwrap();
            if (!tendon_names_.insert(tendon.name).second) {
                return Err("tendon " + tendon.name + " is named as another");
            }
            model_.tendons.push_back(std::move(tendon));
        }
        return Ok(unit);
    }

    /// The body's frame in the world at qpos0, where each body is at its `pose` in its parent.
    Eigen::Isometry3d worldPose(usize body) const {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        for (Option<usize> at = body; at && *at != 0; at = model_.bodies[*at].parent) {
            pose = isometry(model_.bodies[*at].pose) * pose;
        }
        return pose;
    }

    static Model::Pose pose(const Eigen::Isometry3d &transform) {
        return Model::Pose{transform.translation(), Eigen::Quaterniond(transform.rotation()).normalized()};
    }

    static Eigen::Isometry3d isometry(const Model::Pose &pose) {
        Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
        transform.translate(pose.position);
        transform.rotate(pose.rotation);
        return transform;
    }

    /// A connect or weld's two sides: two sites, or body1 and body2 (the world without one).
    struct Sides {
        usize body1{0};
        usize body2{0};
        Option<Model::Pose> site1;
        Option<Model::Pose> site2;
    };

    Result<Sides, std::string> sides(const XMLElement &element) const {
        const auto bodyIndex = [&](const std::string &name) -> Option<usize> {
            for (usize index = 0; index < model_.bodies.size(); ++index) {
                if (model_.bodies[index].name == name) {
                    return index;
                }
            }
            return none;
        };
        const auto site = [&](const std::string &name) -> Option<std::pair<usize, Model::Pose>> {
            for (usize index = 0; index < model_.bodies.size(); ++index) {
                for (const Model::Site &found : model_.bodies[index].sites) {
                    if (found.name == name) {
                        return std::make_pair(index, found.pose);
                    }
                }
            }
            return none;
        };
        Sides sides;
        const Option<std::string> site1 = text(element, "site1");
        const Option<std::string> site2 = text(element, "site2");
        if (site1 || site2) {
            if (!site1 || !site2 || element.Attribute("body1") != nullptr || element.Attribute("body2") != nullptr) {
                return Err(describe(element) + " names not both sites, or sites and bodies");
            }
            const auto first = site(*site1);
            const auto second = site(*site2);
            if (!first || !second) {
                return Err(describe(element) + " names a site that is not defined");
            }
            sides.body1 = first->first;
            sides.site1 = first->second;
            sides.body2 = second->first;
            sides.site2 = second->second;
            return Ok(std::move(sides));
        }
        const Option<std::string> body1 = text(element, "body1");
        const Option<usize> first = body1 ? bodyIndex(*body1) : none;
        const Option<std::string> body2 = text(element, "body2");
        const Option<usize> second = body2 ? bodyIndex(*body2) : Option<usize>(usize{0});
        if (!first || !second) {
            return Err(describe(element) + " names no body1, or a body that is not defined");
        }
        sides.body1 = *first;
        sides.body2 = *second;
        return Ok(std::move(sides));
    }

    Result<Unit, std::string> equalities(const XMLElement &element) {
        std::set<std::string> names;
        for (const XMLElement *child = element.FirstChildElement(); child != nullptr;
             child = child->NextSiblingElement()) {
            const std::string kind = child->Name();
            auto used = settings(*child, "main");
            if (!used) {
                return Err(std::move(used).unwrap_err());
            }
            EqualitySpec spec = used.unwrap()->equality;
            if (auto applied = applyEquality(*child, spec); !applied) {
                return applied;
            }
            if (!spec.active) {
                return Err(describe(*child) + " is inactive, a state of the model the engine does not switch");
            }
            auto soft = softness(*child, spec.soft, spec.solref, spec.solimp);
            if (!soft) {
                return Err(std::move(soft).unwrap_err());
            }
            const std::string name = text(*child, "name").value_or(std::string());
            if (!name.empty() && !names.insert(name).second) {
                return Err("equality " + name + " is named as another");
            }
            Result<Unit, std::string> read = Ok(unit);
            if (kind == "connect" || kind == "weld") {
                read = readLoop(*child, kind == "weld", name, soft.unwrap());
            } else if (kind == "joint" || kind == "tendon") {
                read = readCoupling(*child, kind == "tendon", name, soft.unwrap());
            } else {
                return Err(describe(*child) + " is an equality the engine does not simulate");
            }
            if (!read) {
                return read;
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> readLoop(const XMLElement &element, bool weld, const std::string &name,
                                       const Option<physics::SoftConstraint> &softness) {
        auto found = sides(element);
        if (!found) {
            return Err(std::move(found).unwrap_err());
        }
        const Sides &at = found.unwrap();
        Model::Loop loop;
        loop.name = name;
        loop.kind = weld ? Model::Loop::Kind::Weld : Model::Loop::Kind::Connect;
        loop.body1 = at.body1;
        loop.body2 = at.body2;
        loop.softness = softness;
        if (at.body1 == at.body2) {
            return Err(describe(element) + " joins a body to itself");
        }
        Eigen::Vector3d anchor = Eigen::Vector3d::Zero();
        if (!weld && !at.site1 && element.Attribute("anchor") == nullptr) {
            return Err(describe(element) + " connects bodies at no anchor");
        }
        if (auto read = fixedList<3>(element, "anchor", anchor); !read) {
            return read;
        }
        const Eigen::Isometry3d world1 = worldPose(at.body1);
        const Eigen::Isometry3d world2 = worldPose(at.body2);
        if (at.site1) {
            // MuJoCo holds the sites' positions together, a weld their whole frames; anchor and relpose are unused.
            loop.frame1 = weld ? *at.site1 : Model::Pose{at.site1->position, Eigen::Quaterniond::Identity()};
            loop.frame2 = weld ? *at.site2 : Model::Pose{at.site2->position, Eigen::Quaterniond::Identity()};
        } else if (!weld) {
            loop.frame1.position = anchor;
            loop.frame2.position = world2.inverse() * (world1 * anchor);
        } else {
            loop.frame2.position = anchor;
            Eigen::Matrix<f64, 7, 1> relpose;
            relpose << 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0;
            if (auto read = fixedList<7>(element, "relpose", relpose); !read) {
                return read;
            }
            // MuJoCo's relpose of a zero quaternion is body2's anchor frame seen from body1 at qpos0, and a given one
            // body1's frame as is, which its anchor does not move.
            const Eigen::Quaterniond relative(relpose[3], relpose[4], relpose[5], relpose[6]);
            if (relative.norm() == 0.0) {
                Eigen::Isometry3d frame = world1.inverse() * world2;
                frame.translate(anchor);
                loop.frame1 = pose(frame);
            } else {
                loop.frame1 = Model::Pose{relpose.head<3>(), relative.normalized()};
            }
        }
        if (weld) {
            f64 torquescale = 1.0;
            if (auto read = number(element, "torquescale", torquescale); !read) {
                return read;
            }
            if (torquescale != 1.0) {
                return Err(describe(element) + " scales its torque, which the engine's welds do not");
            }
        }
        model_.loops.push_back(std::move(loop));
        return Ok(unit);
    }

    Result<Unit, std::string> readCoupling(const XMLElement &element, bool tendon, const std::string &name,
                                           const Option<physics::SoftConstraint> &softness) {
        Model::Coupling coupling;
        coupling.name = name;
        coupling.kind = tendon ? Model::Coupling::Kind::Tendon : Model::Coupling::Kind::Joint;
        coupling.softness = softness;
        const Option<std::string> first = text(element, tendon ? "tendon1" : "joint1");
        const Option<std::string> second = text(element, tendon ? "tendon2" : "joint2");
        const auto defined = [&](const std::string &named) {
            return tendon ? tendon_names_.count(named) != 0 : scalarJoint(named) != nullptr;
        };
        if (!first || !defined(*first) || (second && !defined(*second))) {
            return Err(describe(element) + " names no " + (tendon ? "tendon1, or a tendon" : "joint1, or a joint") +
                       (tendon ? " that is not defined" : " that is no hinge or slide"));
        }
        coupling.first = *first;
        coupling.second = second;
        if (auto read = leading(element, "polycoef", coupling.polynomial); !read) {
            return read;
        }
        model_.couplings.push_back(std::move(coupling));
        return Ok(unit);
    }

    std::filesystem::path directory_;
    XMLDocument document_;
    Compiler compiler_;
    /// `<option impratio>`: the soft contacts' sliding friction regularization is their normal's cut by it.
    f64 impratio_{1.0};
    std::map<std::string, DefaultClass> classes_;
    std::map<std::string, usize> meshes_;
    std::map<std::string, usize> materials_;
    /// The image files of the 2D textures, by name.
    std::map<std::string, std::filesystem::path> textures_;
    std::set<std::string> body_names_;
    std::set<std::string> joint_names_;
    std::set<std::string> geom_names_;
    std::set<std::string> site_names_;
    std::set<std::string> tendon_names_;
    MjcfModel model_;
};

} // namespace

Result<MjcfModel, std::string> MjcfModel::read(const std::filesystem::path &path) { return Reader(path).read(); }

const MjcfModel::Body *MjcfModel::body(const std::string &name) const {
    const auto found = std::find_if(bodies.begin(), bodies.end(), [&](const Body &body) { return body.name == name; });
    return found != bodies.end() ? &*found : nullptr;
}

std::vector<std::filesystem::path> MjcfModel::files() const {
    std::vector<std::filesystem::path> referenced = sources;
    for (const MeshAsset &mesh : meshes) {
        referenced.push_back(mesh.file);
    }
    for (const Material &material : materials) {
        if (material.texture) {
            referenced.push_back(*material.texture);
        }
    }
    std::sort(referenced.begin(), referenced.end());
    referenced.erase(std::unique(referenced.begin(), referenced.end()), referenced.end());
    return referenced;
}

} // namespace robotics
} // namespace vernon
