#include "parallel.h"
#include <cmath>
#include <iostream>
#include <vector>
namespace Vernon {

namespace Parallel {

std::vector<std::thread> loop_threads;

void parallelFor(int begin, int end, std::function<void(int)> &&iter_func) {
    if (end <= begin)
        return;
    int core_num = getCoreNum();
    int stride = std::max(1, (end - begin + core_num - 1) / core_num);
    // std::cout << "stride=" << stride << std::endl;
    ParallelFor loop(begin, end, stride, std::forward<std::function<void(int)>>(iter_func));
    if (!loop_threads.size()) {
        loop_threads.resize(core_num - 1);
    }
    int left = begin;
    loop.begin_index += stride;
    for (int i = 0; i < core_num - 1; ++i) {
        loop_threads[i] = std::thread([&loop]() {
            int left;
            {
                std::lock_guard<std::mutex> guard(loop.lock);
                if (loop.finished())
                    return;
                left = loop.begin_index;
                loop.begin_index += loop.stride;
            }
            for (int i = left; i < std::min(left + loop.stride, loop.end_index); ++i)
                loop.func(i);
        });
    }
    for (int i = left; i < left + stride; ++i)
        loop.func(i);
    for (int i = 0; i < core_num - 1; ++i) {
        loop_threads[i].join();
    }
}

} // namespace Parallel

} // namespace Vernon
