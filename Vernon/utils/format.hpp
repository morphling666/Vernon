#ifndef VERNON_FORMAT_HPP
#define VERNON_FORMAT_HPP
#include <iostream>
#include <sstream>

namespace vernon {
namespace utils {

inline void format(std::ostream &os, const std::string &fmt) { os << fmt; }

template <typename T, typename... Args> void format(std::ostream &os, const std::string &fmt, T &&arg, Args &&...args) {
    auto pos = fmt.find("{}");
    if (pos != std::string::npos) {
        os << fmt.substr(0, pos) << arg;
        return format(os, fmt.substr(pos + 2), std::forward<Args>(args)...);
    }
    os << fmt;
}

template <typename... Args> void format(std::ostream &os, const std::string &fmt, Args &&...args) {
    format(os, fmt, std::forward<Args>(args)...);
}

template <typename... Args> std::string format(const std::string &fmt, Args &&...args) {
    std::ostringstream ss;
    format(ss, fmt, std::forward<Args>(args)...);
    return ss.str();
}

template <typename... Args> void print(const std::string &fmt, Args &&...args) {
    format(std::cout, fmt, std::forward<Args>(args)...);
}

template <typename... Args> void println(const std::string &fmt, Args &&...args) {
    format(std::cout, fmt + '\n', std::forward<Args>(args)...);
}

template <typename... Args>
void panic(const std::string &msg, const char *file, int line, const char *func, Args &&...args) {
    format(std::cerr, "[Vernon] Panic at {}:{}({})\n", file, line, func);
    format(std::cerr, msg + '\n', std::forward<Args>(args)...);
    std::abort();
}

template <typename... Args> void panic(const std::string &msg, Args &&...args) {
    format(std::cerr, "[Vernon] Panic: " + msg + '\n', std::forward<Args>(args)...);
    std::abort();
}

} // namespace utils

#define VERNON_PANIC(message, ...) vernon::utils::panic(message, __FILE__, __LINE__, __func__, ##__VA_ARGS__);

#define VERNON_EXPECT(cond, message, ...)                                                                              \
    do {                                                                                                               \
        if (!(cond)) {                                                                                                 \
            std::cerr << "Check failed: " << #cond << "\n";                                                            \
            vernon::utils::panic(message, __FILE__, __LINE__, __func__, ##__VA_ARGS__);                                \
        }                                                                                                              \
    } while (0)

} // namespace vernon

#endif