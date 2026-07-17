#ifndef VERNON_PANIC_HPP
#define VERNON_PANIC_HPP

#include <array>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <string_view>

namespace vernon {
namespace utils {

namespace detail {

inline void raw_stderr_write(std::string_view text) noexcept {
    if (!text.empty()) {
        (void)std::fwrite(text.data(), sizeof(char), text.size(), stderr);
    }
}

} // namespace detail

[[noreturn]] inline void raw_panic(std::string_view message) noexcept {
    detail::raw_stderr_write("[Vernon] Panic: ");
    detail::raw_stderr_write(message);
    detail::raw_stderr_write("\n");
    (void)std::fflush(stderr);
    std::abort();
}

[[noreturn]] inline void raw_panic(std::string_view message, const char *file, int line,
                                   const char *function) noexcept {
    detail::raw_stderr_write("[Vernon] Panic at ");
    detail::raw_stderr_write(file != nullptr ? std::string_view(file) : std::string_view("<unknown>"));
    detail::raw_stderr_write(":");

    std::array<char, 32> line_buffer{};
    const auto conversion = std::to_chars(line_buffer.data(), line_buffer.data() + line_buffer.size(), line);
    if (conversion.ec == std::errc{}) {
        detail::raw_stderr_write(
            std::string_view(line_buffer.data(), static_cast<std::size_t>(conversion.ptr - line_buffer.data())));
    } else {
        detail::raw_stderr_write("?");
    }

    detail::raw_stderr_write("(");
    detail::raw_stderr_write(function != nullptr ? std::string_view(function) : std::string_view("<unknown>"));
    detail::raw_stderr_write(")\n");
    detail::raw_stderr_write(message);
    detail::raw_stderr_write("\n");
    (void)std::fflush(stderr);
    std::abort();
}

} // namespace utils
} // namespace vernon

#endif // VERNON_PANIC_HPP
