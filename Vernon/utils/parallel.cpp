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
    for (int i = 0; i < worker_num; ++i) {
        ExecThreadKind exec_kind = i == 0 ? ExecThreadKind::MainThread : ExecThreadKind::WorkerThread;
        int stride = avg;
        if (rem > 0) {
            stride += 1;
            --rem;
        }
        TaskGraphManager::createTask(exec_kind, [base_idx, stride, func]() {
            for (int idx = base_idx; idx != base_idx + stride; ++idx) {
                func(idx);
            }
        });
        base_idx += stride;
    }
    TaskGraphManager::completeAll();
}

} // namespace vernon::utils
