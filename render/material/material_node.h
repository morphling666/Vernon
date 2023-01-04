#ifndef MATERIALNODE_H
#define MATERIALNODE_H

#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <list>
#include <string>
#include <vector>
#include <any>
#include <eigen3/Eigen/Eigen>

#include "reflection/reflection.h"

namespace Vernon {

struct Sampler2D {
    Sampler2D() {
        sampler = -1;
    }
    Sampler2D(int s) {
        sampler = s;
    }
    Sampler2D(const Sampler2D &s) {
        sampler = s.sampler;
    }
    Sampler2D &operator=(const Sampler2D &s) {
        sampler = s.sampler;
        return *this;
    }
    int sampler;
};

class MaterialNode
{
public:
    MaterialNode() {}
    template<typename T>
    void insertInput(const std::string &name, T&& value) {
        node_inputs[name] = value;
    }
    template<typename T>
    void insertOutput(const std::string &name, T&& value) {
        node_outputs[name] = value;
    }
    virtual void nodeInit(const std::string &name, int id) {
        node_name = name;
        node_id = id;
    }
    void setFunctionCode(const std::string &code) { function_code = code; }
    virtual std::string &codeGenerate();
    virtual std::string &codeCaller();
    std::string &getFunctionCode() { return function_code; }
    std::unordered_map<std::string, std::any> node_inputs;
    std::unordered_map<std::string, std::any> node_outputs;
    // <port_name, <node_id, set<port_names>>>
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> inputs_connection;
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> outputs_connection;
    std::string function_code;
    std::string caller_code;
    std::string function_name;

    std::string node_name;
    int node_id;
    bool is_param_node = false;
    bool is_input_node = false;
    std::unordered_map<std::string, std::string> param_list;
    std::unordered_map<std::string, std::string> uniform_param_list;
    std::unordered_map<std::string, std::string> expr;
};

class BlinnPhongMaterialNode : public MaterialNode
{
public:
    BlinnPhongMaterialNode() {
        insertInput<Eigen::Vector3f>("base_color", Eigen::Vector3f::Zero());
        insertInput<Eigen::Vector3f>("normal", Eigen::Vector3f(0.5, 0.5, 0.5));
        insertInput<Eigen::Vector3f>("emissive_color", Eigen::Vector3f::Zero());
        insertInput<Eigen::Vector3f>("occlusion_color", Eigen::Vector3f::Zero());
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "blinnPhong" + std::to_string(node_id);
        expr["base_color"] = "\tvec3 color(0.0);\n";
        expr["normal"] = "\tvec3 t, b;\n \
                LocalBasis(outNormal, t, b);\n \
                vec3 nt(0.0, 0.0, 1.0);\n \
                vec3 pos_normal = normalize(nt.x * t + nt.y * b + nt.z * outNormal);\n";
    }
    std::string &codeGenerate() override;
};

class PBRMaterialNode : public MaterialNode
{
public:
    PBRMaterialNode() {
        insertInput<Eigen::Vector3f>("base_color", Eigen::Vector3f::Zero());
        insertInput<Eigen::Vector3f>("normal", Eigen::Vector3f(0.5, 0.5, 0.5));
        insertInput<Eigen::Vector3f>("emissive_color", Eigen::Vector3f::Zero());
        insertInput<Eigen::Vector3f>("occlusion_color", Eigen::Vector3f::Zero());
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "physicalBasedRender" + std::to_string(node_id);
        expr["base_color"] = "\tvec3 albedo(1.0);\n";
        expr["normal"] = "\tvec3 t, b;\n \
                LocalBasis(outNormal, t, b);\n \
                vec3 nt(0.0, 0.0, 1.0);\n \
                vec3 N = normalize(nt.x * t + nt.y * b + nt.z * outNormal);\n";
        expr["metallic"] = "F0 = mix(F0, albedo, " + node_name + std::to_string(node_id) + "_metallic);\n";
        std::string default_roughness = node_name + std::to_string(node_id) + "_roughness";
        expr["roughness"] = "float NDF = DistributionGGX(N, H, " + default_roughness + ");\n";
        expr["roughness"] += "float G = GeometrySmith(N, V, L, " + default_roughness + ");\n";
    }
    std::string &codeGenerate() override;
};

class ConstantNode : public MaterialNode {
public:
    ConstantNode() {
        insertOutput<float>("out", 0.0);
    }
    void changeValue(float value) {
        node_outputs["out"] = value;
    }
    void convertToParamNode() {
        is_param_node = true;
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "float " + function_name + "() {\n\treturn ";
        function_code += std::to_string(std::any_cast<float>(node_outputs["out"])) + ";\n}\n";

        return function_code;
    }
};

class ConstantVector2Node : public MaterialNode {
public:
    ConstantVector2Node() {
        insertOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
    }
    void changeValue(Eigen::Vector2f &value) {
        node_outputs["out"] = value;
    }
    void convertToParamNode() {
        is_param_node = true;
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "vec2 " + function_name + "() {\n\treturn ";
        function_code += "vec2(" + std::to_string(std::any_cast<Eigen::Vector2f>(node_outputs["out"]).x()) + ", " +
                    std::to_string(std::any_cast<Eigen::Vector2f>(node_outputs["out"]).y()) + ");\n}\n";
        return function_code;
    }
};

class ConstantVector3Node : public MaterialNode {
public:
    ConstantVector3Node() {
        insertOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
    }
    void convertToParamNode() {
        is_param_node = true;
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    void changeValue(Eigen::Vector3f &value) {
        node_outputs["out"] = value;
    }
    std::string &codeGenerate() override {
        function_code = "vec3 " + function_name + "() {\n\treturn ";
        function_code += "vec3(" + std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["out"]).x()) + ", " +
                    std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["out"]).y()) + ", "+
                    std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["out"]).z()) + ");\n}\n";
        return function_code;
    }
};

class ConstantVector4Node : public MaterialNode {
public:
    ConstantVector4Node() {
        insertOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
    }
    void changeValue(Eigen::Vector4f &value) {
        node_outputs["out"] = value;
    }
    void convertToParamNode() {
        is_param_node = true;
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "constant_" + std::to_string(node_id);
    }
    std::string &codeGenerate() override {
        function_code = "vec4 " + function_name + "() {\n\treturn ";
        function_code += "vec4(" + std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).x()) + ", " +
                    std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).y()) + ", "+
                    std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).z()) + ", "+
                    std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).w()) + ");\n}\n";
        return function_code;
    }
};

class TextureSamplerNode : public MaterialNode {
public:
    TextureSamplerNode() {
        insertInput<Eigen::Vector2f>("UVs", Eigen::Vector2f::Zero());
        insertInput<Sampler2D>("Sampler", Sampler2D());
        insertOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "texture";
    }
    std::string &codeGenerate() override {
        for (auto &input: node_inputs) {
            if (inputs_connection.find(input.first) != inputs_connection.end()) {
                if (node_inputs[input.first].type() == typeid (float)) {
                    param_list[input.first] = std::string("float " + input.first);
                } else if (node_inputs[input.first].type() == typeid (int)) {
                    param_list[input.first] = std::string("int " + input.first);
                } else if (node_inputs[input.first].type() == typeid (Eigen::Vector2f)) {
                    param_list[input.first] = std::string("vec2 " + input.first);
                } else if (node_inputs[input.first].type() == typeid (Eigen::Vector3f)) {
                    param_list[input.first] = std::string("vec3 " + input.first);
                } else if (node_inputs[input.first].type() == typeid (Eigen::Vector4f)) {
                    param_list[input.first] = std::string("vec4 " + input.first);
                }
            } else {
                std::string prefix = node_name + std::to_string(node_id) + "_";
                if (node_inputs[input.first].type() == typeid (float)) {
                    uniform_param_list[input.first] = std::string("uniform float " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid (int)) {
                    uniform_param_list[input.first] = std::string("uniform int " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid (Sampler2D)) {
                    uniform_param_list[input.first] = std::string("uniform sampler2D " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid (Eigen::Vector2f)) {
                    uniform_param_list[input.first] = std::string("uniform vec2 " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid (Eigen::Vector3f)) {
                    uniform_param_list[input.first] = std::string("uniform vec3 " + prefix + input.first);
                } else if (node_inputs[input.first].type() == typeid (Eigen::Vector4f)) {
                    uniform_param_list[input.first] = std::string("uniform vec4 " + prefix + input.first);
                }
                function_code += uniform_param_list[input.first] + ";\n";
            }
        }
        return function_code;
    }
    std::string &codeCaller() override {
        std::string prefix = node_name + std::to_string(node_id) + "_input_";
        std::string sampler_name = node_name + std::to_string(node_id) + "_Sampler";
        caller_code += function_name + "(" + sampler_name + ", ";
        for (auto &param: param_list) {
            caller_code += prefix + param.first;
        }
        caller_code += ");\n";
        return caller_code;
    }
};

class TextureCoordNode : public MaterialNode {
public:
    TextureCoordNode() {
        insertOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
    }
    std::string &codeGenerate() override {
        function_code += "in vec2 texCoord;";
        return function_code;
    }
    std::string &codeCaller() override {
        caller_code += "texCoord;\n";
        return caller_code;
    }
};

template<typename T, int Ns = 2>
class AddNode : public MaterialNode {
public:
    AddNode() {
        for (int i = 0; i < Ns; ++i) {
            insertInput<T>("x" + std::to_string(i), 0.0);
        }
        insertOutput<T>("out", 0.0);
    }
    void nodeInit(const std::string &name, int id) override {
        MaterialNode::nodeInit(name, id);
        function_name = "add_" + std::to_string(node_id) + "_" + std::to_string(Ns);
    }
    std::string &codeGenerate() override {
        function_code = "float " + function_name;
        function_code += "(";
        for (int i = 0; i < Ns; ++i) {
            function_code += "float x" + std::to_string(i);
            if (i == Ns - 1)
                function_code += ") {\n";
            else
                function_code += ", ";
        }
        function_code += "\treturn ";
        for (int i = 0; i < Ns; ++i) {
            function_code += " x" + std::to_string(i);
            if (i == Ns - 1)
                function_code += ";\n}";
            else
                function_code += " + ";
        }
        return function_code;
    }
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

CLASS_REFLECTION(AddNode<float>)
FIELD_BEGIN(AddNode<float>, "AddNode")
    FIELD(node_inputs, AddNode<float>, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, AddNode<float>, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
    REGISTER_TO_FC(MaterialNodeFactory, "Utils")
CLASS_REFLECTION_END

}

#endif // MATERIALNODE_H
