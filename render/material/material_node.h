#ifndef MATERIALNODE_H
#define MATERIALNODE_H

#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <list>
#include <string>
#include <vector>
#include <any>
#include "reflection/reflection.h"

namespace Vernon {

class MaterialNode
{
public:
    MaterialNode() {}
    template<typename T>
    void insertInput(const std::string &name, T value) {
        node_inputs[name] = value;
    }
    template<typename T>
    void insertOutput(const std::string &name, T value) {
        node_outputs[name] = value;
    }
    void setFunctionCode(const std::string &code) { function_code = code; }
    virtual std::string &codeGenerate();
    std::string &getFunctionCode() { return function_code; }
    std::unordered_map<std::string, std::any> node_inputs;
    std::unordered_map<std::string, std::any> node_outputs;
    // <port_name, <node_id, set<port_names>>>
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> inputs_connection;
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> outputs_connection;
    std::string function_code;
    int node_id;
};

template<typename T>
class ConstantNode : public MaterialNode {
public:
    ConstantNode() {
        insertInput<T>("x", 0.0);
        insertOutput<T>("out", 0.0);
    }
    ConstantNode(T value) {
        insertInput<T>("x", 0.0);
        insertOutput<T>("out", value);
    }
    void changeValue(T value) {
        node_outputs["out"] = value;
    }
    std::string &codeGenerate() override {
        function_code = "float c_" + std::to_string(node_id) +
                " = " + std::to_string(std::any_cast<T>(node_outputs["out"])) + ";";
        return function_code;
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

CLASS_REFLECTION(MaterialNode)
FIELD_BEGIN(MaterialNode, "MaterialNode")
    FIELD(node_inputs, MaterialNode, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, MaterialNode, PROPERTY("outputs", SERIALIZABLE))
FIELD_END
    REGISTER_TO_FC(MaterialNodeFactory, "MaterialNode")
CLASS_REFLECTION_END

CLASS_REFLECTION(ConstantNode<float>)
FIELD_BEGIN(ConstantNode<float>, "ConstantNode")
    FIELD(node_inputs, ConstantNode<float>, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, ConstantNode<float>, PROPERTY("outputs", SERIALIZABLE))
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
