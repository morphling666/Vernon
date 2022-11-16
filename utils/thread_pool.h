#ifndef THREADPOOL_H
#define THREADPOOL_H

#include <thread>
#include <atomic>
#include <vector>
#include <queue>
#include <future>

namespace Vernon {

#define MAX_WORKERS_NUMBER  32

class ThreadPool
{
    using Task = std::function<void()>;
protected:
    std::vector<std::thread> workers;
    std::queue<Task> tasks;
    std::mutex lock;
    std::condition_variable task_condition;
    std::atomic<bool> is_run;
public:
    ThreadPool(uint32_t thread_size = 4): is_run(true) {
        while (workers.size() < MAX_WORKERS_NUMBER && thread_size > 0) {
            workers.emplace_back([this]() {
                while(true) {
                    Task task;
                    {
                        std::unique_lock<std::mutex> queue_lock(lock);
                        task_condition.wait(queue_lock, [this]() {
                            return !is_run || !tasks.empty();
                        });
                        if (!is_run && tasks.empty())
                            return;
                        task = std::move(tasks.front());
                        tasks.pop();
                    }
                    task();
                }
            });
            --thread_size;
        }
    }
    template<typename F, typename ...Args>
    auto submit(F &&f, Args &&...args) -> std::future<decltype(f(args...))> {
        if (!is_run) {
            throw std::runtime_error("ThreadPool stopped, can not submit now");
        }
        using RetType = decltype(f(args...));
        auto task = std::make_shared<std::packaged_task<RetType()>>(
            std::bind(std::forward<F>(f), std::forward<Args>(args)...));
        std::future<RetType> future = task->get_future();
        {
            std::lock_guard<std::mutex> queue_lock(lock);
            tasks.emplace([task]() {
                (*task)();
            });
        }
        task_condition.notify_one();
        return future;

    }
    ~ThreadPool() {
        is_run = false;
        task_condition.notify_all();
        for (std::thread &worker: workers) {
            if (worker.joinable())
                worker.join();
        }
    }
};

}

#endif // THREADPOOL_H
