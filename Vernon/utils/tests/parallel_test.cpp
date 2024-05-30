#include "utils/parallel.h"
#include "utils/thread_pool.h"
#include <gtest/gtest.h>
#include <iostream>
#include <omp.h>
using namespace std;
using namespace Vernon;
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

class ParallelTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    ParallelTest() {}
};

TEST_F(ParallelTest, ParallelBasic) {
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
    Vernon::Parallel::parallelFor(0, elem_size, [&nums](int i) { nums[i] = i; });
    //#pragma omp parallel for
    //    for (int i = 0; i < elem_size; ++i) {
    //        nums[i] = i;
    //        std::cout << "thread id=" << omp_get_thread_num() << ",total thread=" << omp_get_num_threads() <<
    //        std::endl;
    //    }
    for (size_t i = 0; i < nums.size(); ++i) {
        EXPECT_EQ(nums[i], i);
    }
}
