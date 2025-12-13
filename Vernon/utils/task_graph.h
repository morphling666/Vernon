#ifndef VERNON_TASK_GRAPH_H
#define VERNON_TASK_GRAPH_H

#include "macro.h"
#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <random>
#include <thread>
#include <unordered_map>
#include <vector>

namespace vernon::utils {

enum class ExecThreadKind : uint8_t { WorkerThread, MainThread };

using TaskHandle = int;

template <typename RetTy> class TaskRef {
public:
    friend class TaskGraph;
    DELETE_ALL(TaskRef)
    TaskHandle handle() const { return handle_; }
    bool isComplete() const { return ret_.wait_for(std::chrono::seconds(0)) == std::future_status::ready; }
    RetTy complete() {
        if constexpr (std::is_void_v<RetTy>) {
            ret_.get(); // OK — just call it
            return;     // no value
        } else {
            return ret_.get();
        }
    }

private:
    TaskRef(TaskHandle handle, std::future<RetTy> future) : handle_(handle), ret_(std::move(future)) {}
    TaskHandle handle_{-1};
    std::future<RetTy> ret_;
};

class TaskGraph {
public:
    using TaskFunc = std::function<void()>;
    struct Task {
        TaskHandle handle{-1};
        ExecThreadKind exec_kind = ExecThreadKind::WorkerThread;
        TaskFunc func{nullptr};
        std::atomic<int> remaining_deps{0};
        std::vector<TaskHandle> children;
    };
    DELETE_ALL(TaskGraph)
    explicit TaskGraph(size_t thread_num = std::thread::hardware_concurrency());

    // Create a task. The executor owns task lifetime via shared_ptr returned to caller.
    TaskHandle createTask(ExecThreadKind exec_kind, TaskFunc f, const std::vector<TaskHandle> &parents = {});

    template <typename F, typename... Args>
    auto createTask(ExecThreadKind exec_kind, const std::vector<TaskHandle> &parents, F &&f, Args &&...args) {

        TaskHandle handle = cur_handle_.fetch_add(1, std::memory_order_acq_rel);
        using RetType = decltype(f(args...));
        auto pkg_task =
            std::make_shared<std::packaged_task<RetType()>>(std::bind(std::forward<F>(f), std::forward<Args>(args)...));
        std::future<RetType> future = pkg_task->get_future();
        bool lanuchable = true;
        {

            std::lock_guard<std::mutex> lk(task_mutex_);
            tasks_[handle] = std::make_unique<Task>();
            Task *task = tasks_[handle].get();
            task->handle = handle;
            task->exec_kind = exec_kind;
            task->func = [pkg_task]() { (*pkg_task)(); };
            for (const auto &dep : parents) {
                if (tasks_.count(dep)) {
                    // when parent task is not complete
                    tasks_[dep]->children.emplace_back(handle);
                    task->remaining_deps.fetch_add(1, std::memory_order_acq_rel);
                    lanuchable = false;
                }
            }
        }
        if (lanuchable) {
            std::unique_lock<std::mutex> lk(task_mutex_);
            Task &task = *tasks_[handle];
            lk.unlock();
            schedule(task);
        }
        return TaskRef<RetType>(handle, std::move(future));
    }
    size_t workerNum() const { return workers_.size(); }
    // blocking and wait task end
    void complete(TaskHandle handle);

    void completeAll();

    bool isComplete(TaskHandle handle);

    // Shutdown pool and join threads
    void shutdown();

    ~TaskGraph();

private:
    // Worker structure (per-thread deque + condvar)
    struct Worker {
        size_t index = 0;
        TaskGraph *owner = nullptr;
        std::deque<TaskHandle> task_queue;
        std::mutex deque_mutex;
        std::condition_variable cv; // notified when tasks are pushed to this worker
    };
    // 0 is main thread worker, others on spawned threads
    std::vector<std::unique_ptr<Worker>> workers_;
    std::vector<std::thread> threads_;
    std::atomic<bool> shutdown_flag_{false};

    // For worker selection
    std::mt19937_64 rng_{std::random_device{}()};

    // Outstanding tasks counter and wait support
    std::atomic<int> cur_handle_{0};
    // std::vector<std::unique_ptr<Task>> tasks_;
    std::unordered_map<TaskHandle, std::unique_ptr<Task>> tasks_;
    std::mutex task_mutex_;

    // scheduling utilities
    size_t randomWorkerIndex();

    void schedule(const Task &task);

    // Execute a task (caller must hold no locks)
    void runTask(TaskHandle handle);

    bool runWorker(size_t idx);

    // Worker main loop
    void workerMain(size_t idx);
};

} // namespace vernon::utils

#endif // VERNON_TASK_GRAPH_H
