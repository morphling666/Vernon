#ifndef PARALLEL_H
#define PARALLEL_H

#include <functional>
#include <thread>

namespace Vernon {

namespace parallel {

extern std::vector<std::thread> loop_threads;

void parallelForLoop(std::function<void(int)> &&iter_func, int total_iters, int iter_per_thread);

} // namespace parallel

} // namespace Vernon

#endif
