#include "task_graph.h"

namespace vernon::utils {

TaskGraph::TaskGraph(size_t thread_num) {
    if (thread_num == 0) {
        thread_num = 1;
    }
    // create workers
    workers_.reserve(thread_num + 1);
    for (size_t i = 0; i < thread_num + 1; ++i) {
        workers_.emplace_back(std::make_unique<Worker>());
        workers_[i]->index = i;
        workers_[i]->owner = this;
    }
    // spawn threads
    for (size_t i = 0; i < thread_num; ++i) {
        threads_.emplace_back(&TaskGraph::workerMain, this, i + 1);
    }
}

TaskGraph::~TaskGraph() { shutdown(); }

// Create a task. The executor owns task lifetime via shared_ptr returned to caller.
TaskHandle TaskGraph::createTask(ExecThreadKind exec_kind, TaskFunc f, const std::vector<TaskHandle> &parents) {

    TaskHandle handle = -1;
    outstanding_num_.fetch_add(1, std::memory_order_acq_rel);
    bool lanuchable = true;
    {
        std::lock_guard<std::mutex> lk(task_mutex_);
        handle = tasks_.size();
        const auto &task = tasks_.emplace_back(std::make_unique<Task>());
        task->handle = handle;
        task->exec_kind = exec_kind;
        task->func = std::move(f);
        for (const auto &dep : parents) {
            if (!tasks_[dep]->compeleted.load(std::memory_order_acquire)) {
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
    return handle;
}

// blocking and wait task end
void TaskGraph::complete(TaskHandle handle) {
    // printf("complete task %d\n", handle);
    Task &task = *tasks_[handle];
    while (!task.compeleted.load(std::memory_order_acquire)) {
        runWorker(0);
    }
}
void TaskGraph::completeAll() {
    while (outstanding_num_.load(std::memory_order_acquire) > 0) {
        runWorker(0);
    }
    tasks_.clear();
}
bool TaskGraph::isComplete(TaskHandle handle) const {
    const Task &task = *tasks_.at(handle);
    return task.compeleted.load(std::memory_order_acquire);
}

// Shutdown pool and join threads
void TaskGraph::shutdown() {
    completeAll();
    bool expected = false;
    if (!shutdown_flag_.compare_exchange_strong(expected, true)) {
        return;
    }
    // notify workers
    for (auto &w : workers_) {
        w->cv.notify_all();
    }
    for (auto &th : threads_) {
        if (th.joinable()) {
            th.join();
        }
    }
}

// scheduling utilities
size_t TaskGraph::randomWorkerIndex() {
    size_t n = workers_.size();
    std::uniform_int_distribution<size_t> dist(1, n - 1);
    return dist(rng_);
}

void TaskGraph::schedule(const Task &task) {
    size_t id = 0;
    if (task.exec_kind == ExecThreadKind::WorkerThread) {
        id = randomWorkerIndex();
    }
    Worker *w = workers_[id].get();
    {
        std::lock_guard<std::mutex> lock(w->deque_mutex);
        w->task_queue.emplace_back(task.handle);
    }
    w->cv.notify_one();
    // printf("scheudle task %d on worker %d\n", task.handle, id);
}
// Execute a task (caller must hold no locks)
void TaskGraph::runTask(TaskHandle handle) {
    // printf("run task %d\n", handle);
    // Execute user function (catch exceptions to avoid thread termination)
    std::unique_lock<std::mutex> lk(task_mutex_);
    Task &t = *tasks_[handle];
    lk.unlock();
    t.func();
    // atomic, if other tasks take current as parent, dependency will not add to childern
    t.compeleted.store(true, std::memory_order_release);
    // safe to resolve children dependency
    for (auto &child : t.children) {
        lk.lock();
        Task &child_task = *tasks_[child];
        lk.unlock();
        // deps will reduce to 0
        if (child_task.remaining_deps.fetch_sub(1, std::memory_order_acq_rel) == 1) {
            schedule(child_task);
        }
    }
    outstanding_num_.fetch_sub(1, std::memory_order_acq_rel);
    // printf("run task %d end\n", handle);
}

bool TaskGraph::runWorker(size_t idx) {
    Worker *self = workers_[idx].get();
    TaskHandle t = -1;

    // 1) Try local pop (LIFO)
    {
        std::lock_guard<std::mutex> lk(self->deque_mutex);
        if (!self->task_queue.empty()) {
            t = self->task_queue.back();
            self->task_queue.pop_back();
        }
    }
    if (t != -1) {
        runTask(t);
        return true;
    }
    // 2) try steal worker
    bool stolen_any = false;
    size_t start = randomWorkerIndex();
    size_t num_workers = workers_.size();
    for (size_t i = 0; i < num_workers && !shutdown_flag_.load(std::memory_order_acquire); ++i) {
        size_t victim_idx = (start + i) % num_workers;
        // don't steal main thread or current thread tasks
        if (victim_idx == idx || victim_idx == 0) {
            continue;
        }
        auto &victim = *workers_[victim_idx];
        // lock victim's deque to steal
        std::unique_lock<std::mutex> vlock(victim.deque_mutex);
        size_t n = victim.task_queue.size();
        if (n == 0) {
            vlock.unlock();
            continue;
        }
        size_t k = std::max<size_t>(1, n / 2); // steal-half
        // steal from front (oldest)
        std::vector<TaskHandle> stolen_tasks;
        stolen_tasks.reserve(k);
        for (size_t s = 0; s < k && !victim.task_queue.empty(); ++s) {
            stolen_tasks.push_back(victim.task_queue.front());
            victim.task_queue.pop_front();
        }
        vlock.unlock();

        if (!stolen_tasks.empty()) {
            // push stolen to local deque (back)
            {
                std::lock_guard<std::mutex> lk(self->deque_mutex);
                for (auto &st : stolen_tasks) {
                    self->task_queue.push_back(st);
                }
            }
            // steal success
            return true;
        }
    }
    // nothing to do
    return false;
}
// Worker main loop
void TaskGraph::workerMain(size_t idx) {
    Worker *self = workers_[idx].get();

    while (!shutdown_flag_.load(std::memory_order_acquire)) {
        if (runWorker(idx)) {
            continue;
        }
        // 3) Nothing to do — sleep and wait on own condition variable
        std::unique_lock<std::mutex> lk(self->deque_mutex);
        self->cv.wait(
            lk, [this, self]() { return shutdown_flag_.load(std::memory_order_acquire) || !self->task_queue.empty(); });
    } // while
}

} // namespace vernon::utils
