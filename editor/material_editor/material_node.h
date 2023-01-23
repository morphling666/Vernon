#ifndef MATERIALNODE_H
#define MATERIALNODE_H

#include <any>
#include <eigen3/Eigen/Eigen>
#include <list>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "reflection/reflection.h"
#include "render/material/material.h"

namespace Vernon {

class MaterialNode {
public:
    MaterialNode() {}
    template <typename T> void insertInput(const std::string &name, T &&value) {
        node_inputs[name] = value;
        inputs_sequence.emplace_back(name);
    }
    template <typename T> void insertOutput(const std::string &name, T &&value) {
        node_outputs[name] = value;
        outputs_sequence.emplace_back(name);
    }
    virtual void nodeInit(const std::string &name, int id) {
        node_name = name;
        node_id = id;
    }
    template <typename T> void insertNodeProperty(const std::string &name, const std::string &pname, T &&value) {
        node_property[name][pname] = value;
    }
    template <typename T> void setInput(const std::string &name, T &&value) { node_inputs[name] = value; }
    template <typename T> void setOutput(const std::string &name, T &&value) { node_outputs[name] = value; }
    template <typename T> void setValue(const std::string &name, T &&value) {
        // std::cout << "type name=" << typeid (T).name() << std::endl;
        if (node_inputs.find(name) != node_inputs.end()) {
            node_inputs[name] = value;
            // std::decay_t<T> val = value;
            _setInput(name, std::decay_t<T>(value));
        } else if (node_outputs.find(name) != node_inputs.end()) {
            node_outputs[name] = value;
            _setOutput(name, std::decay_t<T>(value));
        }
    }
    virtual void _setInput(const std::string &name, std::any &&value) {}
    virtual void _setOutput(const std::string &name, std::any &&value) {}
    void setFunctionCode(const std::string &code) { function_code = code; }
    void codeClear() {
        function_code.clear();
        caller_code.clear();
        param_list.clear();
        uniform_param_list.clear();
    }
    virtual std::string &codeGenerate();
    virtual std::string &codeCaller();
    virtual bool connectionCheck(std::vector<std::pair<std::string, std::any>> &connection) {
        for (auto &c : connection) {
            // type is not equal
            if (node_inputs[c.first].type() != c.second.type()) {
                return false;
            }
        }
        return true;
    }
    std::string &getFunctionCode() { return function_code; }
    virtual void dumpUniformParameters(std::vector<UniformAttribute> &attrs) {
        std::string prefix = node_name + std::to_string(node_id) + "_";
        for (auto &param : uniform_param_list) {
            UniformAttribute attr;
            attr.name = prefix + param.first;
            attr.count = 1;
            attr.value = node_inputs[param.first];
            if (node_inputs[param.first].type() == typeid(float)) {
                attr.type = SCALE_FLOAT;
            } else if (node_inputs[param.first].type() == typeid(int)) {
                attr.type = SCALE_INT;
            } else if (node_inputs[param.first].type() == typeid(Sampler2D)) {
                attr.type = SAMPLER2D;
            } else if (node_inputs[param.first].type() == typeid(Eigen::Vector2f)) {
                attr.type = VECTOR2;
            } else if (node_inputs[param.first].type() == typeid(Eigen::Vector3f)) {
                attr.type = VECTOR3;
            } else if (node_inputs[param.first].type() == typeid(Eigen::Vector4f)) {
                attr.type = VECTOR4;
            } else if (node_inputs[param.first].type() == typeid(Eigen::Matrix3f)) {
                attr.type = MATRIX3x3;
            } else if (node_inputs[param.first].type() == typeid(Eigen::Matrix4f)) {
                attr.type = MATRIX4x4;
            }
            attrs.emplace_back(attr);
        }
    }
    virtual ~MaterialNode() {}

    static std::string typeConvert(const std::type_info &type) {
        if (typeid(int) == type) {
            return "int";
        } else if (typeid(float) == type) {
            return "float";
        } else if (typeid(double) == type) {
            return "double";
        } else if (typeid(Eigen::Vector2f) == type) {
            return "vec2";
        } else if (typeid(Eigen::Vector3f) == type) {
            return "vec3";
        } else if (typeid(Eigen::Vector4f) == type) {
            return "vec4";
        } else if (typeid(Eigen::Matrix<float, 3, 3>) == type) {
            return "mat3";
        } else if (typeid(Eigen::Matrix<float, 4, 4>) == type) {
            return "mat4";
        } else {
            std::cout << "not supported type" << type.name() << std::endl;
        }
        return "";
    }
    // control node ui port
    std::unordered_map<std::string, std::any> node_inputs;
    std::unordered_map<std::string, std::any> node_outputs;
    // port expand
    // <port_name, <subport, value>, ...>
    std::unordered_map<std::string, std::vector<std::pair<std::string, std::any>>> node_inputs_expand;
    std::unordered_map<std::string, std::vector<std::pair<std::string, std::any>>> node_outputs_expand;
    // control node property panel
    // <port_name, <property, value>, ...>
    std::unordered_map<std::string, std::unordered_map<std::string, std::any>> node_property;
    // port insert sequence
    std::vector<std::string> inputs_sequence;
    std::vector<std::string> outputs_sequence;
    // <port_name, <node_id, set<port_names>>>
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> inputs_connection;
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> outputs_connection;
    std::string function_code;
    std::string caller_code;
    std::string function_name;

    std::string node_name;
    int node_id;

    bool expandable = false;

    std::unordered_map<std::string, std::string> param_list;
    std::unordered_map<std::string, std::string> uniform_param_list;
    std::unordered_map<std::string, std::string> expr;
};

class BlinnPhongMaterialNode : public MaterialNode {
public:
    BlinnPhongMaterialNode() {
        insertInput<Eigen::Vector3f>("normal", Eigen::Vector3f(0.5, 0.5, 0.5));
        insertInput<Eigen::Vector3f>("occlusion_color", Eigen::Vector3f::Zero());
        insertOutput<Eigen::Vector3f>("RGB", Eigen::Vector3f::Zero());
        BlinnPhongMaterial material;
        reflection::TypeInfo<BlinnPhongMaterial>::forEachVar(material, [&](auto field, auto &&var) {
            std::string name(field.name.data());
            insertInput(name, var);
            field.property_list.forEach([&](auto property) {
                std::string property_name(property.name.data());
                insertNodeProperty(name, property_name, property.value);
            });
        });
        for (auto &property : node_property) {
            std::cout << "input name: " << property.first;
            for (auto &p : property.second) {
                std::cout << ", property name: " << p.first;
            }
            std::cout << std::endl;
        }
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "blinnPhong" + std::to_string(node_id);
        std::string prefix = node_name + std::to_string(node_id);
        expr["diffuse_color"] = "\tvec3 kd = " + prefix + "_diffuse_color;\n";
        expr["specular_color"] = "\tvec3 ks = " + prefix + "_specular_color;\n";
        expr["ambient_color"] = "\tvec3 ka = " + prefix + "_ambient_color;\n";
        expr["normal"] = "\tvec3 t, b;\n \
                LocalBasis(outNormal, t, b);\n \
                vec3 nt = vec3(0, 0, 1);\n \
                vec3 pos_normal = normalize(nt.x * t + nt.y * b + nt.z * outNormal);\n";
    }
    std::string &codeGenerate() override;
    ~BlinnPhongMaterialNode() {}
};

class PBRMaterialNode : public MaterialNode {
public:
    PBRMaterialNode() {
        insertInput<Eigen::Vector3f>("base_color", Eigen::Vector3f::Zero());
        insertInput<Eigen::Vector3f>("normal", Eigen::Vector3f(0.5, 0.5, 0.5));
        insertInput<Eigen::Vector3f>("emissive_color", Eigen::Vector3f::Zero());
        insertInput<Eigen::Vector3f>("occlusion_color", Eigen::Vector3f::Zero());
        insertOutput<Eigen::Vector3f>("RGB", Eigen::Vector3f::Zero());
        PBRMaterial material;
        reflection::TypeInfo<PBRMaterial>::forEachVar(material, [&](auto field, auto &&var) {
            std::string name(field.name.data());
            insertInput(name, var);
            field.property_list.forEach([&](auto property) {
                std::string property_name(property.name.data());
                insertNodeProperty(name, property_name, property.value);
            });
        });
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "physicalBasedRender" + std::to_string(node_id);
        expr["base_color"] = "\tvec3 albedo = pow(vec3(0.5), vec3(2.2));\n";
        expr["normal"] = "\tvec3 t, b;\n \
                LocalBasis(outNormal, t, b);\n \
                vec3 nt =vec3(0, 0, 1);\n \
                vec3 N = normalize(nt.x * t + nt.y * b + nt.z * outNormal);\n";
        expr["metallic"] = "\tF0 = mix(F0, albedo, " + node_name + std::to_string(node_id) + "_metallic);\n";
        std::string default_roughness = node_name + std::to_string(node_id) + "_roughness";
        expr["roughness"] = "\tfloat NDF = DistributionGGX(N, H, " + default_roughness + ");\n";
        expr["roughness"] += "\tfloat G = GeometrySmith(N, V, L, " + default_roughness + ");\n";
    }
    std::string &codeGenerate() override;
    ~PBRMaterialNode() {}
};

class ConstantNode : public MaterialNode {
public:
    ConstantNode() { insertOutput<float>("R", 0.0); }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "float " + function_name + "() {\n\treturn ";
        function_code += std::to_string(std::any_cast<float>(node_outputs["R"])) + ";\n}\n";

        return function_code;
    }
    ~ConstantNode() {}
};

class ConstantVector2Node : public MaterialNode {
public:
    ConstantVector2Node() {
        insertOutput<Eigen::Vector2f>("RG", Eigen::Vector2f::Zero());
        node_outputs_expand["RG"].emplace_back(std::pair("R", 0.0f));
        node_outputs_expand["RG"].emplace_back(std::pair("G", 0.0f));
        expandable = true;
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "vec2 " + function_name + "() {\n\treturn ";
        function_code += "vec2(" + std::to_string(std::any_cast<Eigen::Vector2f>(node_outputs["RG"]).x()) + ", " +
                         std::to_string(std::any_cast<Eigen::Vector2f>(node_outputs["RG"]).y()) + ");\n}\n";
        return function_code;
    }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id);
        caller_code += "vec2 " + prefix + "_output_RG = ";
        caller_code += function_name + "();\n";
        for (auto &output_connect : outputs_connection) {
            if (output_connect.first == "R") {
                caller_code += "\tfloat " + prefix + "_output_R = ";
                caller_code += prefix + "_output_RG.r;\n";
            } else if (output_connect.first == "G") {
                caller_code += "\tfloat " + prefix + "_output_G = ";
                caller_code += prefix + "_output_RG.g;\n";
            }
        }
        return caller_code;
    }
    ~ConstantVector2Node() {}
};

class ConstantVector3Node : public MaterialNode {
public:
    ConstantVector3Node() {
        insertOutput<Eigen::Vector3f>("RGB", Eigen::Vector3f::Zero());
        insertNodeProperty<Eigen::Vector3f>("RGB", "Color Panel", Eigen::Vector3f::Zero());
        node_outputs_expand["RGB"].emplace_back(std::pair("R", 0.0f));
        node_outputs_expand["RGB"].emplace_back(std::pair("G", 0.0f));
        node_outputs_expand["RGB"].emplace_back(std::pair("B", 0.0f));
        expandable = true;
    }
    void _setOutput(const std::string &name, std::any &&value) override {
        Eigen::Vector4f val = std::any_cast<Eigen::Vector4f>(value);
        setOutput<Eigen::Vector3f>(name, Eigen::Vector3f(val.x(), val.y(), val.z()));
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "vec3 " + function_name + "() {\n\treturn ";
        function_code += "vec3(" + std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["RGB"]).x()) + ", " +
                         std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["RGB"]).y()) + ", " +
                         std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["RGB"]).z()) + ");\n}\n";
        return function_code;
    }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id);
        caller_code += "vec3 " + prefix + "_output_RGB = ";
        caller_code += function_name + "();\n";
        for (auto &output_connect : outputs_connection) {
            if (output_connect.first == "R") {
                caller_code += "\tfloat " + prefix + "_output_R = ";
                caller_code += prefix + "_output_RGB.r;\n";
            } else if (output_connect.first == "G") {
                caller_code += "\tfloat " + prefix + "_output_G = ";
                caller_code += prefix + "_output_RGB.g;\n";
            } else if (output_connect.first == "B") {
                caller_code += "\tfloat " + prefix + "_output_B = ";
                caller_code += prefix + "_output_RGB.b;\n";
            }
        }
        return caller_code;
    }
    ~ConstantVector3Node() {}
};

class ConstantVector4Node : public MaterialNode {
public:
    ConstantVector4Node() {
        insertOutput<Eigen::Vector4f>("RGBA", Eigen::Vector4f::Zero());
        insertNodeProperty<Eigen::Vector4f>("RGBA", "Color Panel", Eigen::Vector4f::Zero());
        node_outputs_expand["RGBA"].emplace_back(std::pair("R", 0.0f));
        node_outputs_expand["RGBA"].emplace_back(std::pair("G", 0.0f));
        node_outputs_expand["RGBA"].emplace_back(std::pair("B", 0.0f));
        node_outputs_expand["RGBA"].emplace_back(std::pair("A", 0.0f));
        node_outputs_expand["RGBA"].emplace_back(
            std::pair<std::string, Eigen::Vector3f>("RGB", Eigen::Vector3f::Zero()));
        expandable = true;
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "vec4 " + function_name + "() {\n\treturn ";
        function_code += "vec4(" + std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["RGBA"]).x()) + ", " +
                         std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["RGBA"]).y()) + ", " +
                         std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["RGBA"]).z()) + ", " +
                         std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["RGBA"]).w()) + ");\n}\n";
        return function_code;
    }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id);
        caller_code += "vec4 " + prefix + "_output_RGBA = ";
        caller_code += function_name + "();\n";
        for (auto &output_connect : outputs_connection) {
            if (output_connect.first == "R") {
                caller_code += "\tfloat " + prefix + "_output_R = ";
                caller_code += prefix + "_output_RGBA.r;\n";
            } else if (output_connect.first == "G") {
                caller_code += "\tfloat " + prefix + "_output_G = ";
                caller_code += prefix + "_output_RGBA.g;\n";
            } else if (output_connect.first == "B") {
                caller_code += "\tfloat " + prefix + "_output_B = ";
                caller_code += prefix + "_output_RGBA.b;\n";
            } else if (output_connect.first == "A") {
                caller_code += "\tfloat " + prefix + "_output_A = ";
                caller_code += prefix + "_output_RGBA.a;\n";
            } else if (output_connect.first == "RGB") {
                caller_code += "\tvec3 " + prefix + "_output_RGB = ";
                caller_code += prefix + "_output_RGBA.rgb;\n";
            }
        }
        return caller_code;
    }
    ~ConstantVector4Node() {}
};

class TextureSamplerNode : public MaterialNode {
public:
    TextureSamplerNode() {
        insertInput<Eigen::Vector2f>("UVs", Eigen::Vector2f::Zero());
        insertInput<Sampler2D>("Sampler", Sampler2D());
        insertOutput<Eigen::Vector3f>("RGB", Eigen::Vector3f::Zero());
        node_outputs_expand["RGB"].emplace_back(std::pair("R", 0.0f));
        node_outputs_expand["RGB"].emplace_back(std::pair("G", 0.0f));
        node_outputs_expand["RGB"].emplace_back(std::pair("B", 0.0f));
        node_outputs_expand["RGB"].emplace_back(std::pair("A", 0.0f));
        node_outputs_expand["RGB"].emplace_back(
            std::pair<std::string, Eigen::Vector4f>("RGBA", Eigen::Vector4f::Zero()));
        Sampler2D sampler;
        reflection::TypeInfo<Sampler2D>::forEachVar(sampler, [&](auto field, auto &&var) {
            std::string name = "Sampler";
            field.property_list.forEach([&](auto property) {
                std::string property_name(property.name.data());
                insertNodeProperty(name, property_name, property.value);
            });
        });
        expandable = true;
    }
    void _setInput(const std::string &name, std::any &&value) override {
        std::cout << "Sampler node set input=" << value.type().name() << std::endl;
        if (value.type() == typeid(std::string) && name == "Sampler") {
            setInput<Sampler2D>("Sampler", Sampler2D(std::any_cast<std::string>(value)));
        } else {
            std::cout << "sampler type name=" << value.type().name() << std::endl;
        }
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "texture";
    }

    std::string &codeGenerate() override {
        for (auto &input : node_inputs) {
            if (inputs_connection.find(input.first) != inputs_connection.end()) {
                if (node_inputs[input.first].type() == typeid(float)) {
                    param_list[input.first] = std::string("float " + input.first);
                } else if (node_inputs[input.first].type() == typeid(int)) {
                    param_list[input.first] = std::string("int " + input.first);
                } else if (node_inputs[input.first].type() == typeid(Eigen::Vector2f)) {
                    param_list[input.first] = std::string("vec2 " + input.first);
                } else if (node_inputs[input.first].type() == typeid(Eigen::Vector3f)) {
                    param_list[input.first] = std::string("vec3 " + input.first);
                } else if (node_inputs[input.first].type() == typeid(Eigen::Vector4f)) {
                    param_list[input.first] = std::string("vec4 " + input.first);
                }
            } else {
                std::string prefix = node_name + std::to_string(node_id) + "_";
                if (node_inputs[input.first].type() == typeid(float)) {
                    uniform_param_list[input.first] = std::string("uniform float " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid(int)) {
                    uniform_param_list[input.first] = std::string("uniform int " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid(Sampler2D)) {
                    uniform_param_list[input.first] = std::string("uniform sampler2D " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid(Eigen::Vector2f)) {
                    uniform_param_list[input.first] = std::string("uniform vec2 " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid(Eigen::Vector3f)) {
                    uniform_param_list[input.first] = std::string("uniform vec3 " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid(Eigen::Vector4f)) {
                    uniform_param_list[input.first] = std::string("uniform vec4 " + prefix + input.first);
                }
                function_code += uniform_param_list[input.first] + ";\n";
            }
        }
        return function_code;
    }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id);
        std::string sampler_name = prefix + "_Sampler";
        caller_code += "vec4 " + prefix + "_output_RGBA = ";
        caller_code += function_name + "(" + sampler_name + ", ";
        for (auto &param : param_list) {
            caller_code += prefix + "_input_" + param.first;
        }
        caller_code += ");\n";
        for (auto &output_connect : outputs_connection) {
            if (output_connect.first == "R") {
                caller_code += "\tfloat " + prefix + "_output_R = ";
                caller_code += prefix + "_output_RGBA.r;\n";
            } else if (output_connect.first == "G") {
                caller_code += "\tfloat " + prefix + "_output_G = ";
                caller_code += prefix + "_output_RGBA.g;\n";
            } else if (output_connect.first == "B") {
                caller_code += "\tfloat " + prefix + "_output_B = ";
                caller_code += prefix + "_output_RGBA.b;\n";
            } else if (output_connect.first == "A") {
                caller_code += "\tfloat " + prefix + "_output_A = ";
                caller_code += prefix + "_output_RGBA.a;\n";
            } else if (output_connect.first == "RGB") {
                caller_code += "\tvec3 " + prefix + "_output_RGB = ";
                caller_code += prefix + "_output_RGBA.rgb;\n";
            }
        }
        return caller_code;
    }
    ~TextureSamplerNode() {}
};

class TextureCoordNode : public MaterialNode {
public:
    TextureCoordNode() { insertOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero()); }
    std::string &codeGenerate() override {
        function_code = "";
        return function_code;
    }
    std::string &codeCaller() override {
        std::string output_name = node_name + std::to_string(node_id) + "_output_" + node_outputs.begin()->first;
        caller_code += typeConvert(node_outputs.begin()->second.type()) + " " + output_name + " = ";
        caller_code += "texCoord;\n";
        return caller_code;
    }
    ~TextureCoordNode() {}
};

class GlobalTimeNode : public MaterialNode {
public:
    GlobalTimeNode() { insertOutput<float>("out", 0.0); }
    void dumpUniformParameters(std::vector<UniformAttribute> &attrs) override {
        UniformAttribute attr;
        attr.name = "time_ms";
        attr.count = 1;
        attr.value = 0.0;
        attr.type = SCALE_FLOAT;
        attrs.emplace_back(attr);
    }
    std::string &codeGenerate() override {
        function_code = "";
        return function_code;
    }
    std::string &codeCaller() override {
        std::string output_name = node_name + std::to_string(node_id) + "_output_" + node_outputs.begin()->first;
        caller_code += typeConvert(node_outputs.begin()->second.type()) + " " + output_name + " = ";
        caller_code += "time_ms;\n";
        return caller_code;
    }
    ~GlobalTimeNode() {}
};

class AddNode : public MaterialNode {
public:
    AddNode() {
        insertInput<float>("A", 0.0f);
        insertInput<float>("B", 0.0f);
        insertOutput<float>("out", 0.f);
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "add_" + std::to_string(node_id);
    }
    bool connectionCheck(std::vector<std::pair<std::string, std::any>> &connection) override {
        if (connection.size() != 2) {
            return false;
        }
        int A_index = -1;
        int B_index = -1;
        for (int i = 0; i < 2; ++i) {
            if (connection[i].first == "A") {
                A_index = i;
            } else if (connection[i].first == "B") {
                B_index = i;
            }
        }
        if (A_index == -1 || B_index == -1) {
            return false;
        }
        if (connection[A_index].second.type() == typeid(int)) {
            setInput<int>("A", 0);
            setInput<int>("B", 0);
            setOutput<int>("out", 0);
            return true;
        } else if (connection[A_index].second.type() == typeid(float)) {
            return true;
        } else if (connection[A_index].second.type() == typeid(Eigen::Vector2f)) {
            setInput<Eigen::Vector2f>("A", Eigen::Vector2f::Zero());
            setInput<Eigen::Vector2f>("B", Eigen::Vector2f::Zero());
            setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
            return true;
        } else if (connection[A_index].second.type() == typeid(Eigen::Vector3f)) {
            setInput<Eigen::Vector3f>("A", Eigen::Vector3f::Zero());
            setInput<Eigen::Vector3f>("B", Eigen::Vector3f::Zero());
            setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
            return true;
        } else if (connection[A_index].second.type() == typeid(Eigen::Vector4f)) {
            setInput<Eigen::Vector4f>("A", Eigen::Vector4f::Zero());
            setInput<Eigen::Vector4f>("B", Eigen::Vector4f::Zero());
            setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
            return true;
        }
        return false;
        /*if (connection[A_index].second.type() == typeid (int)) {
            setInput<int>("A", 0);
            if (connection[B_index].second.type() == typeid (int)) {
                setInput<int>("B", 0);
                setOutput<int>("out", 0);
                return true;
            } else if (connection[B_index].second.type() == typeid (float)) {
                setInput<float>("B", 0.0f);
                setOutput<float>("out", 0.0f);
                return true;
            } else if (connection[B_index].second.type() == typeid (Eigen::Vector2f)) {
                setInput<Eigen::Vector2f>("B", Eigen::Vector2f::Zero());
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (Eigen::Vector3f)) {
                setInput<Eigen::Vector3f>("B", Eigen::Vector3f::Zero());
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (Eigen::Vector4f)) {
                setInput<Eigen::Vector4f>("B", Eigen::Vector4f::Zero());
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid (float)) {
            setInput<float>("A", 0.0f);
            if (connection[B_index].second.type() == typeid (int)) {
                setInput<int>("B", 0);
                setOutput<float>("out", 0);
                return true;
            } else if (connection[B_index].second.type() == typeid (float)) {
                setInput<float>("B", 0.0f);
                setOutput<float>("out", 0.0f);
                return true;
            } else if (connection[B_index].second.type() == typeid (Eigen::Vector2f)) {
                setInput<Eigen::Vector2f>("B", Eigen::Vector2f::Zero());
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (Eigen::Vector3f)) {
                setInput<Eigen::Vector3f>("B", Eigen::Vector3f::Zero());
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (Eigen::Vector4f)) {
                setInput<Eigen::Vector4f>("B", Eigen::Vector4f::Zero());
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid (Eigen::Vector2f)) {
            setInput<Eigen::Vector2f>("A", Eigen::Vector2f::Zero());
            if (connection[B_index].second.type() == typeid (int)) {
                setInput<int>("B", 0);
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (float)) {
                setInput<float>("B", 0.0f);
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid (Eigen::Vector3f)) {
            setInput<Eigen::Vector3f>("A", Eigen::Vector3f::Zero());
            if (connection[B_index].second.type() == typeid (int)) {
                setInput<int>("B", 0);
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (float)) {
                setInput<float>("B", 0.0f);
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid (Eigen::Vector4f)) {
            setInput<Eigen::Vector4f>("A", Eigen::Vector4f::Zero());
            if (connection[B_index].second.type() == typeid (int)) {
                setInput<int>("B", 0);
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid (float)) {
                setInput<float>("B", 0.0f);
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            }
            return false;
        }
        return false;*/
    }
    std::string &codeGenerate() override { return function_code; }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id);
        std::string output_name = prefix + "_output_" + node_outputs.begin()->first;
        caller_code += typeConvert(node_outputs.begin()->second.type()) + " " + output_name + " = ";
        std::string input_prefix = prefix + "_input_";
        caller_code += input_prefix + "A + " + input_prefix + "B;\n";
        return caller_code;
    }
    ~AddNode() {}
};

class MultNode : public MaterialNode {
public:
    MultNode() {
        insertInput<float>("A", 0.0f);
        insertInput<float>("B", 0.0f);
        insertOutput<float>("out", 0.0f);
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "mult_" + std::to_string(node_id);
    }
    bool connectionCheck(std::vector<std::pair<std::string, std::any>> &connection) override {
        if (connection.size() != 2) {
            return false;
        }
        int A_index = -1;
        int B_index = -1;
        for (int i = 0; i < 2; ++i) {
            if (connection[i].first == "A") {
                A_index = i;
            } else if (connection[i].first == "B") {
                B_index = i;
            }
        }
        if (A_index == -1 || B_index == -1) {
            return false;
        }
        if (connection[A_index].second.type() == typeid(int)) {
            setInput<int>("A", 0);
            if (connection[B_index].second.type() == typeid(int)) {
                setInput<int>("B", 0);
                setOutput<int>("out", 0);
                return true;
            } else if (connection[B_index].second.type() == typeid(float)) {
                setInput<float>("B", 0.0f);
                setOutput<float>("out", 0.0f);
                return true;
            } else if (connection[B_index].second.type() == typeid(Eigen::Vector2f)) {
                setInput<Eigen::Vector2f>("B", Eigen::Vector2f::Zero());
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(Eigen::Vector3f)) {
                setInput<Eigen::Vector3f>("B", Eigen::Vector3f::Zero());
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(Eigen::Vector4f)) {
                setInput<Eigen::Vector4f>("B", Eigen::Vector4f::Zero());
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid(float)) {
            setInput<float>("A", 0.0f);
            if (connection[B_index].second.type() == typeid(int)) {
                setInput<int>("B", 0);
                setOutput<float>("out", 0);
                return true;
            } else if (connection[B_index].second.type() == typeid(float)) {
                setInput<float>("B", 0.0f);
                setOutput<float>("out", 0.0f);
                return true;
            } else if (connection[B_index].second.type() == typeid(Eigen::Vector2f)) {
                setInput<Eigen::Vector2f>("B", Eigen::Vector2f::Zero());
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(Eigen::Vector3f)) {
                setInput<Eigen::Vector3f>("B", Eigen::Vector3f::Zero());
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(Eigen::Vector4f)) {
                setInput<Eigen::Vector4f>("B", Eigen::Vector4f::Zero());
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid(Eigen::Vector2f)) {
            setInput<Eigen::Vector2f>("A", Eigen::Vector2f::Zero());
            if (connection[B_index].second.type() == typeid(int)) {
                setInput<int>("B", 0);
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(float)) {
                setInput<float>("B", 0.0f);
                setOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid(Eigen::Vector3f)) {
            setInput<Eigen::Vector3f>("A", Eigen::Vector3f::Zero());
            if (connection[B_index].second.type() == typeid(int)) {
                setInput<int>("B", 0);
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(float)) {
                setInput<float>("B", 0.0f);
                setOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
                return true;
            }
            return false;
        } else if (connection[A_index].second.type() == typeid(Eigen::Vector4f)) {
            setInput<Eigen::Vector4f>("A", Eigen::Vector4f::Zero());
            if (connection[B_index].second.type() == typeid(int)) {
                setInput<int>("B", 0);
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            } else if (connection[B_index].second.type() == typeid(float)) {
                setInput<float>("B", 0.0f);
                setOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
                return true;
            }
            return false;
        }
        return false;
    }
    std::string &codeGenerate() override { return function_code; }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id);
        std::string output_name = prefix + "_output_" + node_outputs.begin()->first;
        caller_code += typeConvert(node_outputs.begin()->second.type()) + " " + output_name + " = ";
        std::string input_prefix = prefix + "_input_";
        caller_code += input_prefix + "A * " + input_prefix + "B;\n";
        return caller_code;
    }
    ~MultNode() {}
};

class CustomedNode : public MaterialNode {
public:
    CustomedNode() {}
    std::string &codeGenerate() { return function_code; }
    std::string &codeCaller() { return caller_code; }
    ~CustomedNode() {}
};

CLASS_REFLECTION(BlinnPhongMaterialNode)
FIELD_BEGIN(BlinnPhongMaterialNode, "BlinnPhongMaterial")
FIELD(node_inputs, MaterialNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, MaterialNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "MaterialNode")
CLASS_REFLECTION_END

CLASS_REFLECTION(PBRMaterialNode)
FIELD_BEGIN(PBRMaterialNode, "PBRMaterial")
FIELD(node_inputs, MaterialNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, MaterialNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "MaterialNode")
CLASS_REFLECTION_END

CLASS_REFLECTION(ConstantNode)
FIELD_BEGIN(ConstantNode, "Constant")
FIELD(node_inputs, ConstantNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, ConstantNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Constants")
CLASS_REFLECTION_END

CLASS_REFLECTION(ConstantVector2Node)
FIELD_BEGIN(ConstantVector2Node, "ConstantVector2")
FIELD(node_inputs, ConstantVector2Node, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, ConstantVector2Node, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Constants")
CLASS_REFLECTION_END

CLASS_REFLECTION(ConstantVector3Node)
FIELD_BEGIN(ConstantVector3Node, "ConstantVector3")
FIELD(node_inputs, ConstantVector3Node, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, ConstantVector3Node, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Constants")
CLASS_REFLECTION_END

CLASS_REFLECTION(ConstantVector4Node)
FIELD_BEGIN(ConstantVector4Node, "ConstantVector4")
FIELD(node_inputs, ConstantVector4Node, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, ConstantVector4Node, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Constants")
CLASS_REFLECTION_END

CLASS_REFLECTION(TextureSamplerNode)
FIELD_BEGIN(TextureSamplerNode, "TextureSampler")
FIELD(node_inputs, TextureSamplerNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, TextureSamplerNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Samplers")
CLASS_REFLECTION_END

CLASS_REFLECTION(TextureCoordNode)
FIELD_BEGIN(TextureCoordNode, "TextureCoord")
FIELD(node_inputs, TextureCoordNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, TextureCoordNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Inputs")
CLASS_REFLECTION_END

CLASS_REFLECTION(GlobalTimeNode)
FIELD_BEGIN(GlobalTimeNode, "GlobalTime")
FIELD(node_inputs, GlobalTimeNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, GlobalTimeNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Inputs")
CLASS_REFLECTION_END

CLASS_REFLECTION(AddNode)
FIELD_BEGIN(AddNode, "Add")
FIELD(node_inputs, AddNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, AddNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Utils")
CLASS_REFLECTION_END

CLASS_REFLECTION(MultNode)
FIELD_BEGIN(MultNode, "Mult")
FIELD(node_inputs, MultNode, PROPERTY("inputs", SERIALIZABLE))
FIELD(node_outputs, MultNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
REGISTER_TO_FC(MaterialNodeFactory, "Utils")
CLASS_REFLECTION_END

} // namespace Vernon

#endif // MATERIALNODE_H
