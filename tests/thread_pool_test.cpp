#include "utils/thread_pool.h"
#include <iostream>
using namespace std;

int g = 0;
std::mutex m;

int test_func(int i) {
    std::lock_guard<std::mutex> test_lock(m);
    std::cout << "input="<<i<< std::endl;
    return i + (++g);
}

template <typename F, typename...Args>
auto parallelForEach(F&& f, Args&&... args) -> std::future<decltype(f(args...))> {
    return std::async(f, args...);
}

int main() {
    int concurrency = std::thread::hardware_concurrency();
    std::cout << "core num="<<concurrency<<std::endl;
    std::future<int> f1 = parallelForEach(test_func, 20);
    std::future<int> f2 = parallelForEach(test_func, 10);
    int res1 = f1.get();
    int res2= f2.get();
    std::cout << "f1 result=" << res1 << std::endl;
    std::cout << "f2 result=" << res2 << std::endl;
	return 0;
}
