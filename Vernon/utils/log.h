#ifndef LOGGER_H
#define LOGGER_H

#include "utils/format.hpp"

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace vernon {

// --- Severity levels (ordered for filtering: Trace < Debug < ... < Fatal) ---
enum class LogLevel {
    Trace = 0,
    Debug = 1,
    Info = 2,
    Warning = 3,
    Error = 4,
    Fatal = 5,
};

// Format flags for default formatter (time, location, message).
enum LoggerFormat_ : int {
    MessageLog = 1,
    FileLog = 2,
    FunctionLog = 4,
    TimeLog = 8,
};
using LoggerFormat = int;

// --- Log record (immutable value type) ---
struct LogRecord {
    LogLevel severity;
    std::string logger_name;
    std::string message;
    const char *file{nullptr};
    const char *function{nullptr};
    int line{0};
    std::chrono::system_clock::time_point timestamp;
    // Optional structured fields (key-value); may be empty.
    std::vector<std::pair<std::string, std::string>> fields;
};

// --- Formatter: produces string from LogRecord ---
class IFormatter {
public:
    virtual ~IFormatter() = default;
    virtual std::string format(const LogRecord &record) const = 0;
};

// --- Sink: receives formatted string and writes to destination ---
class ISink {
public:
    virtual ~ISink() = default;
    virtual void write(const std::string &formatted) = 0;
};

// --- Logger (front-end): level filter, build record, dispatch to sinks ---
class Logger {
public:
    explicit Logger(std::string name);

    void setLevel(LogLevel level);
    void addSink(std::shared_ptr<ISink> sink);
    void clearSinks();
    void setFormatter(std::shared_ptr<IFormatter> formatter);
    void setFormat(LoggerFormat format);

    template <typename... Args>
    void trace(const std::string &message, const char *file, const char *function, int line, const Args &...args) {
        log(LogLevel::Trace, message, file, function, line, args...);
    }
    template <typename... Args>
    void debug(const std::string &message, const char *file, const char *function, int line, const Args &...args) {
        log(LogLevel::Debug, message, file, function, line, args...);
    }
    template <typename... Args>
    void info(const std::string &message, const char *file, const char *function, int line, const Args &...args) {
        log(LogLevel::Info, message, file, function, line, args...);
    }
    template <typename... Args>
    void warning(const std::string &message, const char *file, const char *function, int line, const Args &...args) {
        log(LogLevel::Warning, message, file, function, line, args...);
    }
    template <typename... Args>
    void error(const std::string &message, const char *file, const char *function, int line, const Args &...args) {
        log(LogLevel::Error, message, file, function, line, args...);
    }
    template <typename... Args>
    void fatal(const std::string &message, const char *file, const char *function, int line, const Args &...args) {
        log(LogLevel::Fatal, message, file, function, line, args...);
    }

private:
    template <typename... Args>
    void log(LogLevel severity, const std::string &message, const char *file, const char *function, int line,
             const Args &...args) {
        std::vector<std::shared_ptr<ISink>> sinks_copy;
        std::shared_ptr<IFormatter> formatter_copy;
        LogLevel level_copy = LogLevel::Trace;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            level_copy = level_;
            sinks_copy = sinks_;
            formatter_copy = formatter_;
        }
        if (severity < level_copy) {
            return;
        }
        if (sinks_copy.empty() || !formatter_copy) {
            return;
        }
        auto formatted_message = utils::try_format(message, args...);
        std::string message_str;
        if (formatted_message.is_ok()) {
            message_str = std::move(formatted_message).unwrap();
        } else {
            message_str = message;
            message_str += " [format error]";
        }
        LogRecord record{};
        record.severity = severity;
        record.logger_name = name_;
        record.message = std::move(message_str);
        record.file = file;
        record.function = function;
        record.line = line;
        record.timestamp = std::chrono::system_clock::now();
        std::string formatted = formatter_copy->format(record);
        for (const auto &sink : sinks_copy) {
            sink->write(formatted);
        }
    }

    std::string name_;
    LogLevel level_;
    std::vector<std::shared_ptr<ISink>> sinks_;
    std::shared_ptr<IFormatter> formatter_;
    mutable std::mutex config_mutex_;
};

// --- Registry: get logger by name (same name => same logger) ---
class Logging {
public:
    static Logging &instance() {
        static Logging logging;
        return logging;
    }
    Logger &getLogger(std::string_view name);

private:
    Logging() = default;
    std::mutex registry_mutex_;
    std::unordered_map<std::string, std::unique_ptr<Logger>> loggers_;
};

// --- Sink factories (concrete: console, file) ---
std::shared_ptr<ISink> makeConsoleSink(bool std_error = false);
std::shared_ptr<ISink> makeFileSink(const std::string &path);

// --- Macros: capture __FILE__, __func__, __LINE__ ---
#define VLogging vernon::Logging::instance()
#define VTrace(message, ...) trace(message, __FILE__, __func__, __LINE__, ##__VA_ARGS__)
#define VDebug(message, ...) debug(message, __FILE__, __func__, __LINE__, ##__VA_ARGS__)
#define VInfo(message, ...) info(message, __FILE__, __func__, __LINE__, ##__VA_ARGS__)
#define VWarning(message, ...) warning(message, __FILE__, __func__, __LINE__, ##__VA_ARGS__)
#define VError(message, ...) error(message, __FILE__, __func__, __LINE__, ##__VA_ARGS__)
#define VFatal(message, ...) fatal(message, __FILE__, __func__, __LINE__, ##__VA_ARGS__)

} // namespace vernon

#endif
