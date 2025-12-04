#include "utils/parallel.h"
#include "utils/task_graph.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <future>
#include <gtest/gtest.h>
#include <iostream>

using namespace std;
using namespace vernon;
int g = 0;
std::mutex m;

int test_func(int i) {
    std::lock_guard<std::mutex> test_lock(m);
    std::cout << "input=" << i << std::endl;
    return i + (++g);
}

template <typename F, typename... Args>
auto parallelForEach(F &&f, Args &&...args) -> std::future<decltype(f(args...))> {
    return std::async(f, args...);
}

TEST(ParallelTest, ParallelBasic) {
    int concurrency = std::thread::hardware_concurrency();
    std::cout << "core num=" << concurrency << std::endl;
    std::future<int> f1 = parallelForEach(test_func, 20);
    std::future<int> f2 = parallelForEach(test_func, 10);
    int res1 = f1.get();
    int res2 = f2.get();
    std::cout << "f1 result=" << res1 << std::endl;
    std::cout << "f2 result=" << res2 << std::endl;
    EXPECT_EQ(g, 2);
    const int elem_size = 100000;
    std::vector<int> nums(elem_size, 0);
    vernon::Parallel::parallelFor(0, elem_size, [&nums](int i) { nums[i] = i; });
    // #pragma omp parallel for
    //     for (int i = 0; i < elem_size; ++i) {
    //         nums[i] = i;
    //         std::cout << "thread id=" << omp_get_thread_num() << ",total thread=" << omp_get_num_threads() <<
    //         std::endl;
    //     }
    for (size_t i = 0; i < nums.size(); ++i) {
        EXPECT_EQ(nums[i], i);
    }
}

TEST(ParallelTest, TaskGraphWithoutDep) {
    utils::TaskGraph pool;

    std::atomic<int> counter = 0;
    int tasks = 2000;

    for (int i = 0; i < tasks; ++i) {
        auto tref = pool.createTask(utils::ExecThreadKind::WorkerThread, {}, [i, &counter]() {
            // simulate short workload
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            counter.fetch_add(1, std::memory_order_relaxed);
            return counter.load(std::memory_order_acquire);
        });
    }
    pool.completeAll();

    pool.shutdown();
    EXPECT_EQ(counter.load(std::memory_order_acquire), tasks);
}

TEST(ParallelTest, TaskGraphWithDep) {
    utils::TaskGraph exec(4);
    auto tA = exec.createTask(utils::ExecThreadKind::WorkerThread, []() {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        std::cout << "A done on worker\n";
    });

    auto tC = exec.createTask(utils::ExecThreadKind::WorkerThread,
                              []() {
                                  std::this_thread::sleep_for(std::chrono::milliseconds(60));
                                  std::cout << "C done on worker\n";
                              },
                              {tA});

    auto tB = exec.createTask(utils::ExecThreadKind::MainThread,
                              []() { std::cout << "B running on main thread (after A and C)\n"; }, {tA, tC});
    // Alternatively block for all to finish:
    exec.complete(tB);

    EXPECT_EQ(exec.isComplete(tA), true);
    EXPECT_EQ(exec.isComplete(tC), true);
    EXPECT_EQ(exec.isComplete(tB), true);
}