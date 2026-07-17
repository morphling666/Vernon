#ifndef VERNON_FORMAT_HPP
#define VERNON_FORMAT_HPP

#include "result.hpp"
#include "types.h"

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon {
namespace utils {

// -----------------------------------------------------------------------------
// Format errors are values because malformed input is an expected failure.
// -----------------------------------------------------------------------------
enum class FormatErrorCode : u8 {
    MissingClosingBrace,
    StrayClosingBrace,
    NumericOverflow,
    ArgumentIndexOutOfRange,
    ArgumentMismatch,
    MixedIndexing,
    InvalidTypeSpecifier,
    ValueFormattingFailed,
    OutputFailure,
};

struct FormatError {
    FormatErrorCode code;
    Option<usize> position;
};

// -----------------------------------------------------------------------------
// format_to_n result type
// -----------------------------------------------------------------------------
template <typename OutputIt> struct format_to_n_result {
    OutputIt out;
    usize written;
    usize total_size;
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
    usize position = 0;
};

// -----------------------------------------------------------------------------
// Parse format string into segments (literal + replacement fields).
// Supports {}, {0}, {1}, {:...}, {{, }}.
// -----------------------------------------------------------------------------
inline Result<std::vector<segment>, FormatError> parse_format_string(std::string_view fmt) {
    std::vector<segment> segments;
    usize i = 0;
    const usize n = fmt.size();
    bool uses_auto_index = false;
    bool uses_explicit_index = false;

    const auto parse_number = [&fmt, n](usize &cursor, int &value) -> Option<FormatError> {
        value = 0;
        while (cursor < n && fmt[cursor] >= '0' && fmt[cursor] <= '9') {
            const int digit = static_cast<int>(fmt[cursor] - '0');
            if (value > (std::numeric_limits<int>::max() - digit) / 10) {
                return FormatError{FormatErrorCode::NumericOverflow, cursor};
            }
            value = value * 10 + digit;
            ++cursor;
        }
        return none;
    };

    while (i < n) {
        if (fmt[i] == '{') {
            if (i + 1 < n && fmt[i + 1] == '{') {
                segments.push_back(segment{segment_kind::literal, "{", {}, i});
                i += 2;
                continue;
            }
            const usize field_position = i;
            // Replacement field: { [index] [ : spec ] }
            ++i;
            format_spec spec;
            // Optional argument index
            if (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                if (Option<FormatError> error = parse_number(i, spec.arg_index)) {
                    return Err<FormatError>(error.unwrap());
                }
                uses_explicit_index = true;
            } else {
                uses_auto_index = true;
            }
            if (uses_auto_index && uses_explicit_index) {
                return Err<FormatError>(FormatError{FormatErrorCode::MixedIndexing, Option<usize>(field_position)});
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
                if (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                    if (Option<FormatError> error = parse_number(i, spec.width)) {
                        return Err<FormatError>(error.unwrap());
                    }
                }
                // Optional .precision
                if (i < n && fmt[i] == '.') {
                    ++i;
                    spec.precision = 0;
                    if (i < n && fmt[i] >= '0' && fmt[i] <= '9') {
                        if (Option<FormatError> error = parse_number(i, spec.precision)) {
                            return Err<FormatError>(error.unwrap());
                        }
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
            if (i >= n) {
                return Err<FormatError>(
                    FormatError{FormatErrorCode::MissingClosingBrace, Option<usize>(field_position)});
            }
            if (fmt[i] != '}') {
                return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, Option<usize>(i)});
            }
            ++i;
            segments.push_back(segment{segment_kind::replacement, {}, spec, field_position});
        } else if (fmt[i] == '}') {
            if (i + 1 < n && fmt[i + 1] == '}') {
                segments.push_back(segment{segment_kind::literal, "}", {}, i});
                i += 2;
                continue;
            }
            return Err<FormatError>(FormatError{FormatErrorCode::StrayClosingBrace, Option<usize>(i)});
        } else {
            const usize start = i;
            while (i < n && fmt[i] != '{' && fmt[i] != '}')
                ++i;
            segments.push_back(segment{segment_kind::literal, std::string(fmt.substr(start, i - start)), {}, start});
        }
    }
    return Ok<std::vector<segment>>(std::move(segments));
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

// Integers: d, x, X, o
template <typename T>
typename std::enable_if<std::is_integral<T>::value && std::is_signed<T>::value, Result<Unit, FormatError>>::type
format_value_impl(std::string &out, T value, const format_spec &spec) {
    if (spec.type != '\0' && spec.type != 'd' && spec.type != 'x' && spec.type != 'X' && spec.type != 'o') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    char buf[32];
    int n = 0;
    if (spec.type == 'x' || spec.type == 'X') {
        unsigned long long u =
            value < 0 ? static_cast<unsigned long long>(static_cast<typename std::make_unsigned<T>::type>(value))
                      : static_cast<unsigned long long>(value);
        n = std::snprintf(buf, sizeof(buf), spec.type == 'X' ? "%llX" : "%llx", u);
    } else if (spec.type == 'o') {
        unsigned long long u =
            value < 0 ? static_cast<unsigned long long>(static_cast<typename std::make_unsigned<T>::type>(value))
                      : static_cast<unsigned long long>(value);
        n = std::snprintf(buf, sizeof(buf), "%llo", u);
    } else {
        n = std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(value));
    }
    if (n < 0 || static_cast<usize>(n) >= sizeof(buf)) {
        return Err<FormatError>(FormatError{FormatErrorCode::ValueFormattingFailed, none});
    }
    append_padded(out, std::string_view(buf, static_cast<usize>(n)), spec);
    return Ok<Unit>(unit);
}

template <typename T>
typename std::enable_if<std::is_integral<T>::value && std::is_unsigned<T>::value, Result<Unit, FormatError>>::type
format_value_impl(std::string &out, T value, const format_spec &spec) {
    if (spec.type != '\0' && spec.type != 'd' && spec.type != 'x' && spec.type != 'X' && spec.type != 'o') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    char buf[32];
    int n = 0;
    if (spec.type == 'x' || spec.type == 'X') {
        n = std::snprintf(buf, sizeof(buf), spec.type == 'X' ? "%llX" : "%llx", static_cast<unsigned long long>(value));
    } else if (spec.type == 'o') {
        n = std::snprintf(buf, sizeof(buf), "%llo", static_cast<unsigned long long>(value));
    } else {
        n = std::snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(value));
    }
    if (n < 0 || static_cast<usize>(n) >= sizeof(buf)) {
        return Err<FormatError>(FormatError{FormatErrorCode::ValueFormattingFailed, none});
    }
    append_padded(out, std::string_view(buf, static_cast<usize>(n)), spec);
    return Ok<Unit>(unit);
}

// Floats: f, e, g (+ precision). Use fixed buffer; if %f overflows (huge/small values), fall back to %e.
template <typename T>
typename std::enable_if<std::is_floating_point<T>::value, Result<Unit, FormatError>>::type
format_value_impl(std::string &out, T value, const format_spec &spec) {
    if (spec.type != '\0' && spec.type != 'f' && spec.type != 'F' && spec.type != 'e' && spec.type != 'E' &&
        spec.type != 'g' && spec.type != 'G') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    char buf[128];
    int prec = spec.precision >= 0 ? spec.precision : 6;
    int n = 0;
    if (spec.type == 'e' || spec.type == 'E')
        n = std::snprintf(buf, sizeof(buf), spec.type == 'E' ? "%.*E" : "%.*e", prec, value);
    else if (spec.type == 'g' || spec.type == 'G')
        n = std::snprintf(buf, sizeof(buf), spec.type == 'G' ? "%.*G" : "%.*g", prec, value);
    else {
        n = std::snprintf(buf, sizeof(buf), spec.type == 'F' ? "%.*F" : "%.*f", prec, value);
        // %f can produce very long output for huge or tiny values; snprintf returns would-be length
        if (n >= 0 && static_cast<usize>(n) >= sizeof(buf)) {
            n = std::snprintf(buf, sizeof(buf), "%.*e", prec, value);
        }
    }
    if (n < 0 || static_cast<usize>(n) >= sizeof(buf)) {
        return Err<FormatError>(FormatError{FormatErrorCode::ValueFormattingFailed, none});
    }
    append_padded(out, std::string_view(buf, static_cast<usize>(n)), spec);
    return Ok<Unit>(unit);
}

// String and character
inline Result<Unit, FormatError> format_value_impl(std::string &out, const char *value, const format_spec &spec) {
    if (spec.type != '\0' && spec.type != 's' && spec.type != 'p') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    if (spec.type == 'p') {
        char buf[24];
        int n = std::snprintf(buf, sizeof(buf), "%p", static_cast<const void *>(value));
        if (n < 0 || static_cast<usize>(n) >= sizeof(buf)) {
            return Err<FormatError>(FormatError{FormatErrorCode::ValueFormattingFailed, none});
        }
        append_padded(out, std::string_view(buf, static_cast<usize>(n)), spec);
        return Ok<Unit>(unit);
    }
    if (!value)
        value = "";
    std::string_view s(value);
    if (spec.precision >= 0 && static_cast<std::size_t>(spec.precision) < s.size())
        s = s.substr(0, static_cast<std::size_t>(spec.precision));
    append_padded(out, s, spec);
    return Ok<Unit>(unit);
}

inline Result<Unit, FormatError> format_value_impl(std::string &out, std::string_view value, const format_spec &spec) {
    if (spec.type != '\0' && spec.type != 's') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    std::string_view s = value;
    if (spec.precision >= 0 && static_cast<std::size_t>(spec.precision) < s.size())
        s = s.substr(0, static_cast<std::size_t>(spec.precision));
    append_padded(out, s, spec);
    return Ok<Unit>(unit);
}

inline Result<Unit, FormatError> format_value_impl(std::string &out, const std::string &value,
                                                   const format_spec &spec) {
    return format_value_impl(out, std::string_view(value), spec);
}

inline Result<Unit, FormatError> format_value_impl(std::string &out, char value, const format_spec &spec) {
    if (spec.type != '\0' && spec.type != 'c') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    append_padded(out, std::string_view(&value, 1), spec);
    return Ok<Unit>(unit);
}

// Pointer (optional p)
template <typename T>
Result<Unit, FormatError> format_value_impl(std::string &out, const T *value, const format_spec &spec) {
    if (spec.type == 'p' || spec.type == '\0') {
        char buf[24];
        int n = std::snprintf(buf, sizeof(buf), "%p", static_cast<const void *>(value));
        if (n < 0 || static_cast<usize>(n) >= sizeof(buf)) {
            return Err<FormatError>(FormatError{FormatErrorCode::ValueFormattingFailed, none});
        }
        append_padded(out, std::string_view(buf, static_cast<usize>(n)), spec);
        return Ok<Unit>(unit);
    }
    return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
}

// Fallback: stream-insertable types (e.g. user-defined, or default for int/float when no spec)
template <typename T>
typename std::enable_if<!std::is_integral<typename std::decay<T>::type>::value &&
                            !std::is_floating_point<typename std::decay<T>::type>::value &&
                            !std::is_same<typename std::decay<T>::type, char>::value &&
                            !std::is_same<typename std::decay<T>::type, std::string>::value &&
                            !std::is_same<typename std::decay<T>::type, const char *>::value &&
                            !std::is_pointer<typename std::decay<T>::type>::value,
                        Result<Unit, FormatError>>::type
format_value_impl(std::string &out, T &&value, const format_spec &spec) {
    if (spec.type != '\0') {
        return Err<FormatError>(FormatError{FormatErrorCode::InvalidTypeSpecifier, none});
    }
    std::ostringstream ss;
    ss << std::forward<T>(value);
    if (ss.fail()) {
        return Err<FormatError>(FormatError{FormatErrorCode::ValueFormattingFailed, none});
    }
    append_padded(out, ss.str(), spec);
    return Ok<Unit>(unit);
}

template <typename T> Result<Unit, FormatError> format_value(std::string &out, T &&value, const format_spec &spec) {
    return format_value_impl(out, std::forward<T>(value), spec);
}

// Helper: call fn with the i-th element of the tuple (Args...).
template <usize I = 0, typename Tuple, typename F>
Result<Unit, FormatError> with_arg_at(Tuple &tuple, usize index, F &&function) {
    if constexpr (I < std::tuple_size<std::decay_t<Tuple>>::value) {
        if (I == index) {
            return function(std::get<I>(tuple));
        }
        return with_arg_at<I + 1>(tuple, index, std::forward<F>(function));
    }
    return Err<FormatError>(FormatError{FormatErrorCode::ArgumentIndexOutOfRange, none});
}

// Single-buffer format: parse once, reserve, append segments (no ostringstream).
template <typename... Args> Result<std::string, FormatError> format_impl(std::string_view fmt_sv, Args &&...args) {
    auto parsed = parse_format_string(fmt_sv);
    if (parsed.is_err()) {
        return Err<FormatError>(std::move(parsed).unwrap_err());
    }
    std::vector<segment> segments = std::move(parsed).unwrap();
    std::string result;
    usize est = fmt_sv.size();
    const usize num_args = sizeof...(args);
    est += num_args * 24;
    result.reserve(est);

    auto arguments = std::forward_as_tuple(std::forward<Args>(args)...);
    usize next_auto_index = 0;

    for (const segment &seg : segments) {
        if (seg.kind == segment_kind::literal) {
            result.append(seg.literal);
            continue;
        }
        const format_spec &spec = seg.spec;
        const usize arg_index =
            spec.arg_index == format_spec::kAutoIndex ? next_auto_index : static_cast<usize>(spec.arg_index);
        if (arg_index >= num_args) {
            const FormatErrorCode code = spec.arg_index == format_spec::kAutoIndex
                                             ? FormatErrorCode::ArgumentMismatch
                                             : FormatErrorCode::ArgumentIndexOutOfRange;
            return Err<FormatError>(FormatError{code, Option<usize>(seg.position)});
        }
        auto value_result = with_arg_at(arguments, arg_index, [&result, &spec](auto &&argument) {
            return format_value(result, std::forward<decltype(argument)>(argument), spec);
        });
        if (value_result.is_err()) {
            FormatError error = std::move(value_result).unwrap_err();
            if (!error.position) {
                error.position = seg.position;
            }
            return Err<FormatError>(std::move(error));
        }
        if (spec.arg_index == format_spec::kAutoIndex)
            ++next_auto_index;
    }
    return Ok<std::string>(std::move(result));
}

} // namespace detail

// -----------------------------------------------------------------------------
// Public API
// -----------------------------------------------------------------------------

template <typename... Args>
Result<Unit, FormatError> format(std::ostream &output, std::string_view fmt, Args &&...args) {
    auto formatted = detail::format_impl(fmt, std::forward<Args>(args)...);
    if (formatted.is_err()) {
        return Err<FormatError>(std::move(formatted).unwrap_err());
    }
    output << formatted.unwrap();
    if (output.fail()) {
        return Err<FormatError>(FormatError{FormatErrorCode::OutputFailure, none});
    }
    return Ok<Unit>(unit);
}

template <typename... Args> Result<std::string, FormatError> try_format(std::string_view fmt, Args &&...args) {
    return detail::format_impl(fmt, std::forward<Args>(args)...);
}

template <typename... Args> std::string format(std::string_view fmt, Args &&...args) {
    auto formatted = try_format(fmt, std::forward<Args>(args)...);
    if (formatted.is_ok()) {
        return std::move(formatted).unwrap();
    }
    raw_panic(fmt);
}

template <typename OutputIt, typename... Args>
Result<OutputIt, FormatError> format_to(OutputIt out, std::string_view fmt, Args &&...args) {
    auto formatted = detail::format_impl(fmt, std::forward<Args>(args)...);
    if (formatted.is_err()) {
        return Err<FormatError>(std::move(formatted).unwrap_err());
    }
    for (char c : formatted.unwrap())
        *out++ = c;
    return Ok<OutputIt>(std::move(out));
}

template <typename OutputIt, typename... Args>
Result<format_to_n_result<OutputIt>, FormatError> format_to_n(OutputIt out, usize count, std::string_view fmt,
                                                              Args &&...args) {
    auto formatted = detail::format_impl(fmt, std::forward<Args>(args)...);
    if (formatted.is_err()) {
        return Err<FormatError>(std::move(formatted).unwrap_err());
    }
    const std::string &buffer = formatted.unwrap();
    const usize to_write = (std::min)(count, buffer.size());
    auto it = out;
    for (usize i = 0; i < to_write; ++i)
        *it++ = buffer[i];
    return Ok<format_to_n_result<OutputIt>>({std::move(it), to_write, buffer.size()});
}

template <typename... Args> void print(std::string_view fmt, Args &&...args) {
    auto formatted = try_format(fmt, std::forward<Args>(args)...);
    if (formatted.is_ok()) {
        std::cout << formatted.unwrap();
    } else {
        std::cout << "[format error] " << fmt;
    }
}

template <typename... Args> void println(std::string_view fmt, Args &&...args) {
    print(fmt, std::forward<Args>(args)...);
    std::cout << '\n';
}

template <typename... Args>
[[noreturn]] void panic(std::string_view message, const char *file, int line, const char *function, Args &&...args) {
    auto formatted = try_format(message, std::forward<Args>(args)...);
    if (formatted.is_ok()) {
        raw_panic(formatted.unwrap(), file, line, function);
    }
    raw_panic(message, file, line, function);
}

template <typename... Args> [[noreturn]] void panic(std::string_view message, Args &&...args) {
    auto formatted = try_format(message, std::forward<Args>(args)...);
    if (formatted.is_ok()) {
        raw_panic(formatted.unwrap());
    }
    raw_panic(message);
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
