#ifndef TICK_H
#define TICK_H

#include <chrono>
#include <functional>
#include <thread>
using namespace std::chrono_literals;

namespace vernon {
namespace utils {

class Tick {
public:
    Tick(const std::chrono::duration<double> &duration) : _duration(duration), force_stop(false), is_stop(false) {}
    void start(std::function<bool()> task, std::function<void()> end_callback) {
        force_stop = false;
        is_stop = false;
        _start = std::chrono::high_resolution_clock::now();
        exec_thread.reset(new std::thread([this, task, end_callback]() {
            while (!force_stop && !timeout()) {
                if (task()) {
                    break;
                }
            }
            end_callback();
        }));
    }
    std::chrono::duration<double> elapsed() const { return std::chrono::high_resolution_clock::now() - _start; }
    bool timeout() const { return elapsed() >= _duration; }
    void stop() {
        force_stop = true;
        exec_thread->join();
        is_stop = true;
    }
    bool finish() const { return timeout() || is_stop; }
    ~Tick() {
        if (exec_thread && !is_stop)
            stop();
    }

protected:
    std::unique_ptr<std::thread> exec_thread;
    std::chrono::time_point<std::chrono::high_resolution_clock> _start;
    std::chrono::duration<double> _duration;
    bool force_stop;
    bool is_stop;
};

class LogicTick {
public:
    LogicTick(const std::chrono::duration<double> &duration) : _duration(duration), force_stop(false) {}
    void start(const std::chrono::duration<double> &step, std::function<bool()> task,
               std::function<void()> end_callback) {
        _start = 0ms;
        exec_thread.reset(new std::thread([this, step, task, end_callback]() {
            while (!force_stop || !timeout()) {
                if (task()) {
                    break;
                }
                _start += step;
            }
            end_callback();
        }));
    }
    std::chrono::duration<double> elapsed() const { return _start; }
    bool timeout() const { return elapsed() >= _duration; }
    void stop() {
        force_stop = true;
        exec_thread->join();
    }
    ~LogicTick() {
        if (exec_thread)
            stop();
    }

protected:
    std::unique_ptr<std::thread> exec_thread;
    std::chrono::duration<double> _start;
    std::chrono::duration<double> _duration;
    bool force_stop;
};

} // namespace utils
} // namespace vernon

#endif