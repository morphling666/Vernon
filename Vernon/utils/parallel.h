#ifndef VERNON_PARALLEL_H
#define VERNON_PARALLEL_H

#include "common.hpp"
#include "task_graph.h"
#include "type_trait.hpp"

namespace vernon::utils {
class TaskGraphManager : public Singleton<TaskGraph> {
public:
    // Create a task. The executor owns task lifetime via shared_ptr returned to caller.
    static TaskHandle createTask(ExecThreadKind exec_kind, TaskGraph::TaskFunc f,
                                 const std::vector<TaskHandle> &parents = {});

    template <typename F, typename... Args>
    static auto createTask(ExecThreadKind exec_kind, const std::vector<TaskHandle> &parents, F &&f, Args &&...args) {

        return instance().createTask(exec_kind, parents, std::forward<F>(f), std::forward<Args>(args)...);
    }
    static size_t workerNum();
    // blocking and wait task end
    static void complete(TaskHandle handle);

    static void completeAll();

    static bool isComplete(TaskHandle handle);

    // Shutdown pool and join threads
    static void shutdown();
};

template <typename IterTy, typename F>
std::enable_if_t<!is_random_access_iter<IterTy>, void> parallelFor(IterTy begin, IterTy end, F func) {
    size_t worker_num = TaskGraphManager::workerNum();
    std::vector<TaskHandle> handles;
    for (auto iter = begin; iter != end; ++iter) {
        handles.push_back(TaskGraphManager::createTask(ExecThreadKind::WorkerThread, [iter, func]() { func(*iter); }));
    }
    for (const auto &handle : handles) {
        TaskGraphManager::complete(handle);
    }
}

template <typename IterTy, typename F>
std::enable_if_t<is_random_access_iter<IterTy>, void> parallelFor(IterTy begin, IterTy end, F func) {
    size_t worker_num = TaskGraphManager::workerNum();
    size_t size = end - begin;
    size_t avg = size / worker_num;
    size_t rem = size % worker_num;
    IterTy base_iter = begin;
    std::vector<TaskHandle> handles;
    for (int i = 0; i < worker_num; ++i) {
        ExecThreadKind exec_kind = ExecThreadKind::WorkerThread;
        size_t stride = avg;
        if (rem > 0) {
            stride += 1;
            --rem;
        }
        if (stride > 0) {
            handles.push_back(TaskGraphManager::createTask(exec_kind, [base_iter, stride, func]() {
                for (auto it = base_iter; it != base_iter + stride; ++it) {
                    func(*it);
                }
            }));
        }
        base_iter += stride;
    }
    for (const auto &handle : handles) {
        TaskGraphManager::complete(handle);
    }
}

void parallelIndexFor(int begin, int end, std::function<void(int)> func);

} // namespace vernon::utils

#endif
