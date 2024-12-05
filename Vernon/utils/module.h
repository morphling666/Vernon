#ifndef VERNON_MODULE_H
#define VERNON_MODULE_H

#include "macro.h"

#include <string>
#include <typeindex>
#include <unordered_map>

namespace Vernon {
namespace Utils {

class Module;

class Port {
public:
    Port() : type_index(std::type_index(typeid(void))), ptr(nullptr), _owner(nullptr) {}
    template <typename T>
    Port(std::string name, T *val, Module *owner = nullptr)
        : _name(std::move(name)), type_index(std::type_index(typeid(T))), ptr(val), _owner(owner) {}
    Port(const Port &port) : type_index(port.type_index) {
        _name = port._name;
        ptr = port.ptr;
        _owner = port._owner;
    }
    Port &operator=(const Port &port) {
        _name = port._name;
        type_index = port.type_index;
        ptr = port.ptr;
        _owner = port._owner;
        return *this;
    }
    template <typename T> T *get() {
        if (type_index == std::type_index(typeid(T))) {
            return reinterpret_cast<T *>(ptr);
        }
        return nullptr;
    }
    template <typename T> const T *get() const {
        if (type_index == std::type_index(typeid(T))) {
            return reinterpret_cast<const T *>(ptr);
        }
        return nullptr;
    }
    bool valid() const { return ptr; }
    const Module *owner() const { return _owner; }
    const std::string &name() const { return _name; }

private:
    std::string _name;
    std::type_index type_index;
    void *ptr;
    Module *_owner;
};

class Module {
public:
    using Ports = std::unordered_map<std::string, Port>;
    template <typename... PortT> Module(const PortT &...port) { (connect(port), ...); }
    virtual void update() {}
    Ports &inputs() { return _inputs; }
    Ports &outputs() { return _outputs; }

private:
    void connect(const Port &port) {
        if (port.valid())
            _inputs[port.name()] = port;
    }
    Ports _inputs;
    Ports _outputs;
};

} // namespace Utils
} // namespace Vernon

#endif