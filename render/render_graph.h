#pragma once
#ifndef RENDER_GRAPH_H
#define RENDER_GRAPH_H

#include "mesh_render_pass.h"
#include "render_pass.h"
#include "utils/graph.h"

namespace Vernon {
namespace Render {

template <typename... Args> class RenderPassFactory {
public:
    static RenderPassFactory &instance() {
        static RenderPassFactory factory;
        return factory;
    }
    void *getObject(const std::string &cls_name, Args &&...args) {
        if (construct_func_map.find(cls_name) == construct_func_map.end())
            return nullptr;
        return construct_func_map[cls_name](std::forward<Args>(args)...);
    }
    void registerClass(const std::string &cls_name, std::function<void *(Args &&...)> func) {
        construct_func_map[cls_name] = func;
    }

private:
    RenderPassFactory() {}
    std::unordered_map<std::string, std::function<void *(Args &&...)>> construct_func_map;
};

template <typename T, typename... Args> class RenderPassCreator {
public:
    struct RegisterHelper {
        RegisterHelper() { RenderPassFactory<Args...>::instance().registerClass(typeid(T).name(), constructObject); }
    };
    static T *constructObject(Args &&...args) { return new T(std::forward<Args>(args)...); }

private:
    RegisterHelper cls_register;
};

void registerRenderPasses();

class RenderGraph {
public:
    RenderGraph();
    void setFixedThreadNumber(int thread_num);
    template <typename T, typename... Args> T *buildPass(Args &&...args) {
        T *pass = (T *)RenderPassFactory<Args...>::instance().getObject(typeid(T).name(), std::forward<Args>(args)...);
        if (pass == nullptr) {
            printf("not find render pass\n");
            return nullptr;
        }
        render_sequence.emplace_back(pass->name());
        render_pass_map[pass->name()] = pass;
        return pass;
    }
    template <typename T> T *getPass(const std::string_view &name) {
        if (render_pass_map.find(name) == render_pass_map.end()) {
            printf("not find render pass\n");
            return nullptr;
        }
        return (T *)render_pass_map[name];
    }
    void clear();
    void finalize();
    void render(Scene *scene);
    ~RenderGraph();

protected:
    int thread_num;
    std::list<std::string_view> render_sequence;
    std::unordered_map<std::string_view, RenderPass *> render_pass_map;
    Utils::Graph<std::string_view> render_graph;
};

} // namespace Render
} // namespace Vernon

#endif
