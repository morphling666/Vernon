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
    void setFunctionCode(const std::string &code) { function_code = code; }
    virtual std::string &codeGenerate() {}
    std::string &getFunctionCode() { return function_code; }
    std::unordered_map<std::string, std::any> node_inputs;
    std::unordered_map<std::string, std::any> node_outputs;
    // <port_name, <node_id, set<port_names>>>
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> inputs_connection;
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> outputs_connection;
    std::string function_code;
    int node_id;
};

class BlinnPhongMaterialNode : public MaterialNode
{
public:
    BlinnPhongMaterialNode() {}
    std::string &codeGenerate() override;
};

class PBRMaterialNode : public MaterialNode
{
public:
    PBRMaterialNode() {}
    std::string &codeGenerate() override;
};

class ConstantNode : public MaterialNode {
public:
    ConstantNode() {
        insertInput<float>("Constant", 0.0);
        insertOutput<float>("out", 0.0);
    }
    void changeValue(float value) {
        node_outputs["out"] = value;
    }
    std::string &codeGenerate() override {
        function_code = "float c_" + std::to_string(node_id) + " = ";
        function_code += std::to_string(std::any_cast<float>(node_outputs["out"])) + ";";

        return function_code;
    }
};

class ConstantVector2Node : public MaterialNode {
public:
    ConstantVector2Node() {
        insertInput<Eigen::Vector2f>("Constant", Eigen::Vector2f::Zero());
        insertOutput<Eigen::Vector2f>("out", Eigen::Vector2f::Zero());
    }
    void changeValue(Eigen::Vector2f &value) {
        node_outputs["out"] = value;
    }
    std::string &codeGenerate() override {
        function_code = "vec2 c_" + std::to_string(node_id) + " = ";
            function_code += "vec2(" + std::to_string(std::any_cast<Eigen::Vector2f>(node_outputs["out"]).x()) + ", " +
                    std::to_string(std::any_cast<Eigen::Vector2f>(node_outputs["out"]).y()) + ");";
        return function_code;
    }
};

class ConstantVector3Node : public MaterialNode {
public:
    ConstantVector3Node() {
        insertInput<Eigen::Vector3f>("Constant", Eigen::Vector3f::Zero());
        insertOutput<Eigen::Vector3f>("out", Eigen::Vector3f::Zero());
    }
    void changeValue(Eigen::Vector3f &value) {
        node_outputs["out"] = value;
    }
    std::string &codeGenerate() override {
        function_code = "vec3 c_" + std::to_string(node_id) + " = ";
            function_code += "vec3(" + std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["out"]).x()) + ", " +
                    std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["out"]).y()) + ", "+
                    std::to_string(std::any_cast<Eigen::Vector3f>(node_outputs["out"]).z()) + ");";
        return function_code;
    }
};

class ConstantVector4Node : public MaterialNode {
public:
    ConstantVector4Node() {
        insertInput<Eigen::Vector4f>("Constant", Eigen::Vector4f::Zero());
        insertOutput<Eigen::Vector4f>("out", Eigen::Vector4f::Zero());
    }
    void changeValue(Eigen::Vector4f &value) {
        node_outputs["out"] = value;
    }
    std::string &codeGenerate() override {
        function_code = "vec4 c_" + std::to_string(node_id) + " = ";
            function_code += "vec4(" + std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).x()) + ", " +
                    std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).y()) + ", "+
                    std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).z()) + ", "+
                    std::to_string(std::any_cast<Eigen::Vector4f>(node_outputs["out"]).w()) + ");";
        return function_code;
    }
};

//class CustomNode : public MaterialNode {
//public:
//    CustomNode() {
//        insertInput<Eigen::Vector4f>("in", Eigen::Vector3f::Zero());
//        insertOutput<Eigen::Vector4f>("out", Eigen::Vector3f::Zero());
//    }
//    std::string &codeGenerate() override {
//        return function_code;
//    }
//};

//class InputDataNode : public MaterialNode {
//public:
//    InputDataNode() {
//        insertInput<Eigen::Vector4f>("in", Eigen::Vector3f::Zero());
//        insertOutput<Eigen::Vector4f>("out", Eigen::Vector3f::Zero());
//    }
//    std::string &codeGenerate() override {
//        return function_code;
//    }
//};

template<typename T, int Ns = 2>
class AddNode : public MaterialNode {
public:
    AddNode() {
        for (int i = 0; i < Ns; ++i) {
            insertInput<T>("x" + std::to_string(i), 0.0);
        }
        insertOutput<T>("out", 0.0);
    }
    std::string &codeGenerate() {
        function_code = "float add" + std::to_string(Ns);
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

CLASS_REFLECTION(AddNode<float>)
FIELD_BEGIN(AddNode<float>, "AddNode")
    FIELD(node_inputs, AddNode<float>, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, AddNode<float>, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
    REGISTER_TO_FC(MaterialNodeFactory, "Utils")
CLASS_REFLECTION_END

}

#endif // MATERIALNODE_H
