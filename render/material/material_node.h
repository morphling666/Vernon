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
    virtual std::string &codeGenerate() { return function_code; }
    std::string &getFunctionCode() { return function_code; }
    std::unordered_map<std::string, std::any> node_inputs;
    std::unordered_map<std::string, std::any> node_outputs;
    // <port_name, <node_id, set<port_names>>>
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> inputs_connection;
    std::unordered_map<std::string, std::unordered_map<int, std::unordered_set<std::string>>> outputs_connection;
    //std::vector<std::any> node_outputs;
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
        function_code = std::string(typeid (T).name()) + " c_" + std::to_string(node_id) +
                " = " + std::to_string(std::any_cast<T>(node_outputs["out"]));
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
};

VERNON_REGISTER(MaterialNode)
BODY_BEGIN(MaterialNode, "MaterialNode")
    FIELD(node_inputs, MaterialNode, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, MaterialNode, PROPERTY("outputs", SERIALIZABLE))
BODY_END

VERNON_REGISTER(ConstantNode<float>)
BODY_BEGIN(ConstantNode<float>, "ConstantNode")
    FIELD(node_inputs, ConstantNode<float>, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, ConstantNode<float>, PROPERTY("outputs", SERIALIZABLE))
BODY_END

VERNON_REGISTER(AddNode<float>)
BODY_BEGIN(AddNode<float>, "AddNode")
    FIELD(node_inputs, AddNode<float>, PROPERTY("inputs", SERIALIZABLE))
    FIELD(node_outputs, AddNode<float>, PROPERTY("outputs", SERIALIZABLE))
BODY_END

}

#endif // MATERIALNODE_H
