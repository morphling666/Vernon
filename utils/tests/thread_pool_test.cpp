#include "utils/parallel.h"
#include "utils/thread_pool.h"
#include <iostream>
#include <omp.h>
using namespace std;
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

std::vector<int> nums;

void setValue(int i) { nums[i] = i; }

int main() {
    //    int concurrency = std::thread::hardware_concurrency();
    //    std::cout << "core num="<<concurrency<<std::endl;
    //    std::future<int> f1 = parallelForEach(test_func, 20);
    //    std::future<int> f2 = parallelForEach(test_func, 10);
    //    int res1 = f1.get();
    //    int res2= f2.get();
    //    std::cout << "f1 result=" << res1 << std::endl;
    //    std::cout << "f2 result=" << res2 << std::endl;
    const int elem_size = 100000;
    nums.resize(elem_size, 0);
    //    Vernon::parallel::parallelFor(0, elem_size, [](int i) {
    //        nums[i] = i;
    //    });
#pragma omp parallel for
    for (int i = 0; i < elem_size; ++i) {
        nums[i] = i;
        std::cout << "thread id=" << omp_get_thread_num() << ",total thread=" << omp_get_num_threads() << std::endl;
    }
    for (size_t i = 0; i < nums.size(); ++i) {
        // std::cout << i << " ";
        if (nums[i] != i)
            std::cout << i << " ";
    }
    std::cout << std::endl;
    return 0;
}
