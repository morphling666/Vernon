#ifndef STRING_UTILS_H
#define STRING_UTILS_H
#include <cassert>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace Vernon {
namespace Utils {

std::vector<std::string> splitString(const std::string &str_to_split, const std::string &split_str);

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

} // namespace Utils
} // namespace Vernon

#endif
