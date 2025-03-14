#ifndef VERNON_MODULE_H
#define VERNON_MODULE_H

#include "event.h"
#include "macro.h"

#include <list>
#include <string>
#include <typeindex>
#include <unordered_map>

namespace vernon {
namespace utils {

class Module;

class Port {
public:
    Port() = default;
    template <typename T>
    Port(std::string name, T *val, Module *owner = nullptr)
        : _name(std::move(name)), type_index(std::type_index(typeid(T))), ptr(val), _owner(owner) {}
    Port(const Port &port) { *this = port; }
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
    Module *owner() { return _owner; }
    void invalidate() {
        _owner = nullptr;
        ptr = nullptr;
    }
    const std::string &name() const { return _name; }

private:
    std::string _name;
    std::type_index type_index{typeid(void)};
    void *ptr{nullptr};
    Module *_owner{nullptr};
};

class Module : public utils::EventBundle {
public:
    using Ports = std::list<Port>;
    template <typename... PortT> Module(PortT &&...port) { (addInPort(std::forward<PortT>(port)), ...); }
    void addInPort(const Port &port) { addPort(port, _inputs); }
    void addOutPort(const Port &port) { addPort(port, _outputs); }
    Ports &inputs() { return _inputs; }
    Ports &outputs() { return _outputs; }
    const Ports &inputs() const { return _inputs; }
    const Ports &outputs() const { return _outputs; }
    virtual ~Module() {
        for (auto &output : _outputs) {
            output.invalidate();
        }
    }

protected:
    static void addPort(const Port &port, Ports &ports) {
        if (port.valid()) {
            ports.emplace_back(port);
        }
    }

private:
    Ports _inputs;
    Ports _outputs;
};

} // namespace utils
} // namespace vernon

#endif