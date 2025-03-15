#ifndef TIMER_H
#define TIMER_H

#include <functional>
#include <thread>

namespace vernon {
namespace utils {

class Timer {
public:
    Timer(int interval, std::function<void()> callback) : func(callback), _interval(interval), loop_count(1) {}
    void start() {
        std::thread t([this]() {
            while (loop_count) {
                std::this_thread::sleep_for(std::chrono::milliseconds(_interval));
                func();
                --loop_count;
            }
        });
        t.detach();
    }
    void stop() { loop_count = 0; }

protected:
    std::function<void()> func;
    int _interval;
    int loop_count;
};

} // namespace utils
} // namespace vernon

#endif