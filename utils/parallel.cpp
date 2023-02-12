#include "parallel.h"
#include <vector>

namespace Vernon {

namespace parallel {

std::vector<std::thread> loop_threads;
const int core_num = 4;

void loopHandler(std::function<void(int)> &&iter_func, int start, int end) {
    for (int i = start; i < end; ++i) {
        iter_func(i);
    }
}

void parallelForLoop(std::function<void(int)> &&iter_func, int total_iters, int iter_per_thread) {
    if (iter_per_thread >= total_iters) {
        for (int i = 0; i < total_iters; ++i) {
            iter_func(i);
        }
        return;
    }
    int start = iter_per_thread;
    int end = iter_per_thread;
    if (loop_threads.size()) {
        loop_threads.resize(core_num - 1);
    }
    int extra_threads = 0;
    for (int i = 0; i < core_num - 1; ++i) {
        if (start >= total_iters)
            break;
        ++extra_threads;
        end = std::min(start + iter_per_thread, total_iters);
        loop_threads.emplace_back(
            std::thread(loopHandler, std::forward<std::function<void(int)>>(iter_func), start, end));
        start = end;
    }
    for (int i = start; i < end; ++i) {
        iter_func(i);
    }
    for (int i = 0; i < extra_threads; ++i)
        loop_threads[i].join();
}

} // namespace parallel

} // namespace Vernon
