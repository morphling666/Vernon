#include "utils/parallel.h"
#include <gtest/gtest.h>
#include <iostream>
#include <unordered_map>
#include <unordered_set>

using namespace vernon::utils;

TEST(ParallelTest, ParallelFor) {
    int num = 111111;
    std::unordered_set<int> data_set;
    std::unordered_map<int, int> data_map;
    std::vector<int> vector_array(num);
    for (int i = 0; i < num; ++i) {
        data_set.insert(i);
        data_map[i] = i + 2;
    }
    parallelFor(data_set.begin(), data_set.end(),
                [&vector_array, &data_map](const int &val) { vector_array[val] = val; });

    for (int i = 0; i < vector_array.size(); ++i) {
        EXPECT_EQ(vector_array[i], i);
    }
    parallelFor(data_map.begin(), data_map.end(),
                [&vector_array](const auto &val) { vector_array[val.first] = val.second; });
    for (int i = 0; i < vector_array.size(); ++i) {
        EXPECT_EQ(vector_array[i], i + 2);
    }
    parallelFor(vector_array.begin(), vector_array.end(), [](int &val) { val = val + 1; });
    for (int i = 0; i < vector_array.size(); ++i) {
        EXPECT_EQ(vector_array[i], i + 3);
    }
}

TEST(ParallelTest, TaskGraphWithoutDep) {
    TaskGraph pool;

    std::atomic<int> counter = 0;
    int tasks = 2000;

    for (int i = 0; i < tasks; ++i) {
        auto tref = pool.createTask(ExecThreadKind::WorkerThread, {}, [i, &counter]() {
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
    TaskGraph exec(4);
    auto tA = exec.createTask(ExecThreadKind::WorkerThread, []() {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        std::cout << "A done on worker\n";
    });

    auto tC = exec.createTask(ExecThreadKind::WorkerThread,
                              []() {
                                  std::this_thread::sleep_for(std::chrono::milliseconds(60));
                                  std::cout << "C done on worker\n";
                              },
                              {tA});

    auto tB = exec.createTask(ExecThreadKind::MainThread,
                              []() { std::cout << "B running on main thread (after A and C)\n"; }, {tA, tC});
    // Alternatively block for all to finish:
    exec.complete(tB);

    EXPECT_EQ(exec.isComplete(tA), true);
    EXPECT_EQ(exec.isComplete(tC), true);
    EXPECT_EQ(exec.isComplete(tB), true);
}