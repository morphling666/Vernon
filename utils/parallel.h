#ifndef PARALLEL_H
#define PARALLEL_H

#include <functional>
#include <mutex>
#include <thread>

namespace Vernon {

namespace Parallel {

extern std::vector<std::thread> loop_threads;

struct ParallelFor {
    ParallelFor(int begin_, int end_, int stride_, std::function<void(int)> &&func_)
        : func(func_), begin_index(begin_), end_index(end_), stride(stride_) {}
    bool finished() {
        if (begin_index >= end_index)
            return true;
        return false;
    }
    std::function<void(int)> func;
    std::mutex lock;
    int begin_index;
    int end_index;
    int stride;
};

inline int getCoreNum() { return std::thread::hardware_concurrency(); }

void parallelFor(int begin, int end, std::function<void(int)> &&iter_func);

} // namespace Parallel

} // namespace Vernon

#endif
