#include "parallel.h"

namespace vernon::utils {

TaskHandle TaskGraphManager::createTask(ExecThreadKind exec_kind, TaskGraph::TaskFunc f,
                                        const std::vector<TaskHandle> &parents) {
    return instance().createTask(exec_kind, std::move(f), parents);
}

size_t TaskGraphManager::workerNum() { return instance().workerNum(); }

void TaskGraphManager::complete(TaskHandle handle) { instance().complete(handle); }

void TaskGraphManager::completeAll() { instance().completeAll(); }

bool TaskGraphManager::isComplete(TaskHandle handle) { return instance().isComplete(handle); }

// Shutdown pool and join threads
void TaskGraphManager::shutdown() { instance().shutdown(); }

void parallelIndexFor(int begin, int end, std::function<void(int)> func) {
    if (end <= begin) {
        return;
    }
    int worker_num = TaskGraphManager::workerNum();
    int size = end - begin;
    int avg = size / worker_num;
    int rem = size % worker_num;
    int base_idx = begin;
    std::vector<TaskHandle> handles;
    for (int i = 0; i < worker_num; ++i) {
        ExecThreadKind exec_kind = ExecThreadKind::WorkerThread;
        int stride = avg;
        if (rem > 0) {
            stride += 1;
            --rem;
        }
        if (stride > 0) {
            handles.push_back(TaskGraphManager::createTask(exec_kind, [base_idx, stride, func]() {
                for (int idx = base_idx; idx != base_idx + stride; ++idx) {
                    func(idx);
                }
            }));
        }
        base_idx += stride;
    }
    for (auto &handle : handles) {
        TaskGraphManager::complete(handle);
    }
}

} // namespace vernon::utils
