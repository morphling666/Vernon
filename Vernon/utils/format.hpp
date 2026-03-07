#ifndef VERNON_FORMAT_HPP
#define VERNON_FORMAT_HPP

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace vernon {
namespace utils {

// -----------------------------------------------------------------------------
// Format error (C++17; no std::format_error)
// -----------------------------------------------------------------------------
struct format_error : std::runtime_error {
    explicit format_error(const std::string &what) : std::runtime_error(what) {}
};

// -----------------------------------------------------------------------------
// format_to_n result type
// -----------------------------------------------------------------------------
template <typename OutputIt> struct format_to_n_result {
    OutputIt out;
    std::size_t size;
};

namespace detail {

// -----------------------------------------------------------------------------
// Format spec: optional index, width, precision, alignment, fill, type
// -----------------------------------------------------------------------------
struct format_spec {
    static constexpr int kAutoIndex = -1;
    int arg_index = kAutoIndex;
    int width = 0;
    int precision = -1; // -1 means unspecified
    char align = '\0';  // '<' left, '>' right, '^' center
    char fill = ' ';
    char type = '\0'; // d, x, X, o, f, e, g, s, c, p, etc.
};

enum class segment_kind { literal, replacement };

struct segment {
    segment_kind kind = segment_kind::literal;
    std::string literal;
    format_spec spec;
};

// -----------------------------------------------------------------------------
// Parse format string into segments (literal + replacement fields).
// Supports {}, {0}, {1}, {:...}, {{, }}.
// -----------------------------------------------------------------------------
inline std::vector<segment> parse_format_string(std::string_view fmt) {
    std::vector<segment> segments;
    std::size_t i = 0;
    const std::size_t n = fmt.size();

    while (i < n) {
        if (fmt[i] == '{') {
            if (i + 1 < n && fmt[i + 1] == '{') {
                segments.push_back(segment{segment_kind::literal, "{"});
                i += 2;
                continue;
            }
            // Replacement field: { [index] [ : spec ] }
            ++i;
            format_spec spec;
            // Optional argument index
            if (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                spec.arg_index = 0;
                while (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                    spec.arg_index = spec.arg_index * 10 + static_cast<int>(fmt[i] - '0');
                    ++i;
                }
            }
            // Optional : format_spec
            if (i < n && fmt[i] == ':') {
                ++i;
                // Optional fill and align: one char fill then < > ^
                if (i < n) {
                    char c = fmt[i];
                    if (c == '<' || c == '>' || c == '^') {
                        spec.align = c;
                        spec.fill = ' ';
                        ++i;
                    } else if (i + 1 < n) {
                        char next = fmt[i + 1];
                        if (next == '<' || next == '>' || next == '^') {
                            spec.fill = c;
                            spec.align = next;
                            i += 2;
                        }
                    }
                }
                // Optional width
                while (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                    spec.width = spec.width * 10 + static_cast<int>(fmt[i] - '0');
                    ++i;
                }
                // Optional .precision
                if (i < n && fmt[i] == '.') {
                    ++i;
                    spec.precision = 0;
                    while (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                        spec.precision = spec.precision * 10 + static_cast<int>(fmt[i] - '0');
                        ++i;
                    }
                }
                // Optional type
                if (i < n && (fmt[i] == 'd' || fmt[i] == 'x' || fmt[i] == 'X' || fmt[i] == 'o' || fmt[i] == 'f' ||
                              fmt[i] == 'e' || fmt[i] == 'g' || fmt[i] == 'F' || fmt[i] == 'E' || fmt[i] == 'G' ||
                              fmt[i] == 's' || fmt[i] == 'c' || fmt[i] == 'p')) {
                    spec.type = fmt[i];
                    ++i;
                }
            }
            if (i >= n || fmt[i] != '}')
                throw format_error("invalid format string: missing '}'");
            ++i;
            segments.push_back(segment{segment_kind::replacement, {}, spec});
        } else if (fmt[i] == '}') {
            if (i + 1 < n && fmt[i + 1] == '}') {
                segments.push_back(segment{segment_kind::literal, "}"});
                i += 2;
                continue;
            }
            throw format_error("invalid format string: stray '}'");
        } else {
            std::size_t start = i;
            while (i < n && fmt[i] != '{' && fmt[i] != '}')
                ++i;
            segments.push_back(segment{segment_kind::literal, std::string(fmt.substr(start, i - start))});
        }
    }
    return segments;
}

// -----------------------------------------------------------------------------
// Apply width/alignment to a string (pad to width with fill, align left/right/center).
// -----------------------------------------------------------------------------
inline void append_padded(std::string &out, std::string_view value, const format_spec &spec) {
    const int w = spec.width;
    if (w <= 0 || value.size() >= static_cast<std::size_t>(w)) {
        out.append(value);
        return;
    }
    const std::size_t pad = static_cast<std::size_t>(w) - value.size();
    const char fill_c = spec.fill ? spec.fill : ' ';
    switch (spec.align) {
    case '<':
        out.append(value);
        out.append(pad, fill_c);
        break;
    case '^': {
        std::size_t left = pad / 2;
        std::size_t right = pad - left;
        out.append(left, fill_c);
        out.append(value);
        out.append(right, fill_c);
        break;
    }
    case '>':
    default:
        out.append(pad, fill_c);
        out.append(value);
        break;
    }
}

// -----------------------------------------------------------------------------
// Type formatters: append formatted value to string. No global state.
// -----------------------------------------------------------------------------

template <typename T, typename = void> struct has_formatter : std::false_type {};

template <typename T>
struct has_formatter<T, std::void_t<decltype(std::declval<std::ostream &>() << std::declval<T>())>> : std::true_type {};

// Integers: d, x, X, o
template <typename T>
typename std::enable_if<std::is_integral<T>::value && std::is_signed<T>::value, void>::type
format_value_impl(std::string &out, T value, const format_spec &spec) {
    char buf[32];
    int prec = spec.precision >= 0 ? spec.precision : 0;
    if (spec.type == 'x' || spec.type == 'X') {
        unsigned long long u =
            value < 0 ? static_cast<unsigned long long>(static_cast<typename std::make_unsigned<T>::type>(value))
                      : static_cast<unsigned long long>(value);
        int n = std::snprintf(buf, sizeof(buf), spec.type == 'X' ? "%llX" : "%llx", u);
        if (n <= 0)
            throw format_error("integer format error");
        std::string_view s(buf, static_cast<std::size_t>(n));
        append_padded(out, s, spec);
    } else if (spec.type == 'o') {
        unsigned long long u =
            value < 0 ? static_cast<unsigned long long>(static_cast<typename std::make_unsigned<T>::type>(value))
                      : static_cast<unsigned long long>(value);
        int n = std::snprintf(buf, sizeof(buf), "%llo", u);
        if (n <= 0)
            throw format_error("integer format error");
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
    } else {
        // d or default
        int n = std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(value));
        if (n <= 0)
            throw format_error("integer format error");
        (void)prec;
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
    }
}

template <typename T>
typename std::enable_if<std::is_integral<T>::value && std::is_unsigned<T>::value, void>::type
format_value_impl(std::string &out, T value, const format_spec &spec) {
    char buf[32];
    if (spec.type == 'x' || spec.type == 'X') {
        int n =
            std::snprintf(buf, sizeof(buf), spec.type == 'X' ? "%llX" : "%llx", static_cast<unsigned long long>(value));
        if (n <= 0)
            throw format_error("integer format error");
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
    } else if (spec.type == 'o') {
        int n = std::snprintf(buf, sizeof(buf), "%llo", static_cast<unsigned long long>(value));
        if (n <= 0)
            throw format_error("integer format error");
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
    } else {
        int n = std::snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(value));
        if (n <= 0)
            throw format_error("integer format error");
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
    }
}

// Floats: f, e, g (+ precision). Use fixed buffer; if %f overflows (huge/small values), fall back to %e.
template <typename T>
typename std::enable_if<std::is_floating_point<T>::value, void>::type format_value_impl(std::string &out, T value,
                                                                                        const format_spec &spec) {
    char buf[128];
    int prec = spec.precision >= 0 ? spec.precision : 6;
    int n = 0;
    if (spec.type == 'e' || spec.type == 'E')
        n = std::snprintf(buf, sizeof(buf), spec.type == 'E' ? "%.*E" : "%.*e", prec, value);
    else if (spec.type == 'g' || spec.type == 'G')
        n = std::snprintf(buf, sizeof(buf), spec.type == 'G' ? "%.*G" : "%.*g", prec, value);
    else {
        n = std::snprintf(buf, sizeof(buf), "%.*f", prec, value);
        // %f can produce very long output for huge or tiny values; snprintf returns would-be length
        if (n > 0 && static_cast<std::size_t>(n) >= sizeof(buf)) {
            n = std::snprintf(buf, sizeof(buf), "%.*e", prec, value);
        }
    }
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf))
        throw format_error("float format error");
    append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
}

// String and character
inline void format_value_impl(std::string &out, const char *value, const format_spec &spec) {
    if (spec.type == 'p') {
        char buf[24];
        int n = std::snprintf(buf, sizeof(buf), "%p", static_cast<const void *>(value));
        if (n <= 0)
            throw format_error("pointer format error");
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
        return;
    }
    if (!value)
        value = "";
    std::string_view s(value);
    if (spec.precision >= 0 && static_cast<std::size_t>(spec.precision) < s.size())
        s = s.substr(0, static_cast<std::size_t>(spec.precision));
    append_padded(out, s, spec);
}

inline void format_value_impl(std::string &out, const std::string &value, const format_spec &spec) {
    std::string_view s(value);
    if (spec.precision >= 0 && static_cast<std::size_t>(spec.precision) < s.size())
        s = s.substr(0, static_cast<std::size_t>(spec.precision));
    append_padded(out, s, spec);
}

inline void format_value_impl(std::string &out, char value, const format_spec &spec) {
    (void)spec;
    out.push_back(value);
}

// Pointer (optional p)
template <typename T> void format_value_impl(std::string &out, const T *value, const format_spec &spec) {
    if (spec.type == 'p' || spec.type == '\0') {
        char buf[24];
        int n = std::snprintf(buf, sizeof(buf), "%p", static_cast<const void *>(value));
        if (n <= 0)
            throw format_error("pointer format error");
        append_padded(out, std::string_view(buf, static_cast<std::size_t>(n)), spec);
    } else
        throw format_error("invalid type specifier for pointer");
}

// Fallback: stream-insertable types (e.g. user-defined, or default for int/float when no spec)
template <typename T>
typename std::enable_if<!std::is_integral<typename std::decay<T>::type>::value &&
                            !std::is_floating_point<typename std::decay<T>::type>::value &&
                            !std::is_same<typename std::decay<T>::type, char>::value &&
                            !std::is_same<typename std::decay<T>::type, std::string>::value &&
                            !std::is_same<typename std::decay<T>::type, const char *>::value &&
                            !std::is_pointer<typename std::decay<T>::type>::value,
                        void>::type
format_value_impl(std::string &out, T &&value, const format_spec &spec) {
    (void)spec;
    std::ostringstream ss;
    ss << std::forward<T>(value);
    out.append(ss.str());
}

// Dispatch: prefer type spec, else use formatter or stream fallback
template <typename T> void format_value(std::string &out, T &&value, const format_spec &spec) {
    using U = typename std::decay<T>::type;
    if (spec.type != '\0' &&
        !(std::is_integral<U>::value || std::is_floating_point<U>::value || std::is_same<U, char>::value ||
          std::is_same<U, std::string>::value || std::is_same<U, const char *>::value || std::is_pointer<U>::value)) {
        // User type with explicit spec: try stream
        std::ostringstream ss;
        ss << std::forward<T>(value);
        append_padded(out, ss.str(), spec);
        return;
    }
    format_value_impl(out, std::forward<T>(value), spec);
}

// Helper: call fn with the i-th element of the tuple (Args...).
template <typename Tuple, typename F> void with_arg_at(Tuple &t, int index, F fn) {
    int i = 0;
    std::apply(
        [&](auto &&...as) { (void)(((i++ == index) ? (fn(std::forward<decltype(as)>(as)), true) : false) || ...); }, t);
}

// Single-buffer format: parse once, reserve, append segments (no ostringstream).
template <typename... Args> std::string format_impl(std::string_view fmt_sv, Args &&...args) {
    const std::vector<segment> segments = parse_format_string(fmt_sv);
    std::string result;
    std::size_t est = fmt_sv.size();
    const std::size_t num_args = sizeof...(args);
    est += num_args * 24;
    result.reserve(est);

    std::tuple<Args...> t(std::forward<Args>(args)...);
    int next_auto_index = 0;

    for (const segment &seg : segments) {
        if (seg.kind == segment_kind::literal) {
            result.append(seg.literal);
            continue;
        }
        const format_spec &spec = seg.spec;
        int arg_idx = spec.arg_index == format_spec::kAutoIndex ? next_auto_index : spec.arg_index;
        if (arg_idx < 0 || static_cast<std::size_t>(arg_idx) >= num_args)
            throw format_error("argument index out of range");
        with_arg_at(t, arg_idx,
                    [&result, &spec](auto &&a) { format_value(result, std::forward<decltype(a)>(a), spec); });
        if (spec.arg_index == format_spec::kAutoIndex)
            ++next_auto_index;
    }
    return result;
}

// Overload with no args: just interpret literal and {{/}}
inline std::string format_impl(std::string_view fmt_sv) {
    const std::vector<segment> segments = parse_format_string(fmt_sv);
    std::string result;
    result.reserve(fmt_sv.size());
    for (const segment &seg : segments) {
        if (seg.kind == segment_kind::replacement)
            throw format_error("format string has replacement field but no arguments");
        result.append(seg.literal);
    }
    return result;
}

} // namespace detail

// -----------------------------------------------------------------------------
// Public API
// -----------------------------------------------------------------------------

inline void format(std::ostream &os, const std::string &fmt) { os << detail::format_impl(fmt); }

template <typename... Args> void format(std::ostream &os, const std::string &fmt, Args &&...args) {
    std::string buf = detail::format_impl(fmt, std::forward<Args>(args)...);
    os << buf;
}

template <typename... Args> std::string format(const std::string &fmt, Args &&...args) {
    return detail::format_impl(fmt, std::forward<Args>(args)...);
}

template <typename OutputIt, typename... Args>
OutputIt format_to(OutputIt out, const std::string &fmt, Args &&...args) {
    std::string buf = detail::format_impl(fmt, std::forward<Args>(args)...);
    for (char c : buf)
        *out++ = c;
    return out;
}

template <typename OutputIt, typename... Args>
format_to_n_result<OutputIt> format_to_n(OutputIt out, std::size_t n, const std::string &fmt, Args &&...args) {
    std::string buf = detail::format_impl(fmt, std::forward<Args>(args)...);
    std::size_t to_write = (std::min)(n, buf.size());
    auto it = out;
    for (std::size_t i = 0; i < to_write; ++i)
        *it++ = buf[i];
    return {it, to_write};
}

template <typename... Args> void print(const std::string &fmt, Args &&...args) {
    format(std::cout, fmt, std::forward<Args>(args)...);
}

template <typename... Args> void println(const std::string &fmt, Args &&...args) {
    format(std::cout, fmt, std::forward<Args>(args)...);
    std::cout << '\n';
}

template <typename... Args>
void panic(const std::string &msg, const char *file, int line, const char *func, Args &&...args) {
    format(std::cerr, "[Vernon] Panic at {}:{}({})\n", file, line, func);
    format(std::cerr, msg, std::forward<Args>(args)...);
    std::cerr << '\n';
    std::abort();
}

template <typename... Args> void panic(const std::string &msg, Args &&...args) {
    format(std::cerr, "[Vernon] Panic: " + msg + "\n", std::forward<Args>(args)...);
    std::abort();
}

} // namespace utils
} // namespace vernon

#define VERNON_PANIC(message, ...) vernon::utils::panic(message, __FILE__, __LINE__, __func__, ##__VA_ARGS__)

#define VERNON_EXPECT(cond, message, ...)                                                                              \
    do {                                                                                                               \
        if (!(cond)) {                                                                                                 \
            std::cerr << "Check failed: " << #cond << "\n";                                                            \
            vernon::utils::panic(message, __FILE__, __LINE__, __func__, ##__VA_ARGS__);                                \
        }                                                                                                              \
    } while (0)

#endif
