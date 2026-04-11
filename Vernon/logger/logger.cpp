#include "logger/logger.h"

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <sstream>

namespace vernon {

// --- Default formatter: configurable time, level, name, file/line/function, message ---
class DefaultFormatter : public IFormatter {
public:
    explicit DefaultFormatter(LoggerFormat format_flags) : format_flags_(format_flags) {}

    std::string format(const LogRecord &record) const override {
        std::ostringstream out;
        out << levelString(record.severity);
        if ((format_flags_ & TimeLog) != 0) {
            out << timeString(record.timestamp) << " ";
        }
        if ((format_flags_ & FileLog) != 0 && record.file != nullptr) {
            out << "in " << record.file << " ";
        }
        if ((format_flags_ & FunctionLog) != 0 && record.function != nullptr) {
            out << "function: " << record.function << ", line: " << record.line << ", ";
        }
        if ((format_flags_ & MessageLog) != 0) {
            out << record.message << "\n";
        }
        return out.str();
    }

private:
    static std::string levelString(LogLevel level) {
        switch (level) {
        case LogLevel::Trace:
            return " [TRACE]: ";
        case LogLevel::Debug:
            return " [DEBUG]: ";
        case LogLevel::Info:
            return " [INFO]: ";
        case LogLevel::Warning:
            return " [WARNING]: ";
        case LogLevel::Error:
            return " [ERROR]: ";
        case LogLevel::Fatal:
            return " [FATAL]: ";
        default:
            return " [UNKNOWN]: ";
        }
    }
    static std::string timeString(std::chrono::system_clock::time_point time_point) {
        std::time_t time_val = std::chrono::system_clock::to_time_t(time_point);
        char mbstr[100];
        if (std::strftime(mbstr, sizeof(mbstr), "%A %c", std::localtime(&time_val)) != 0) {
            return std::string(mbstr);
        }
        return "";
    }
    LoggerFormat format_flags_;
};

// --- Console sink: write to stdout or stderr (serialized per sink) ---
class ConsoleSink : public ISink {
public:
    enum class Stream { Stdout, Stderr };
    explicit ConsoleSink(Stream stream) : stream_(stream == Stream::Stdout ? &std::cout : &std::cerr) {}

    void write(const std::string &formatted) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stream_ != nullptr) {
            *stream_ << formatted << std::flush;
        }
    }

private:
    std::ostream *stream_;
    std::mutex mutex_;
};

// --- File sink: append to a single file (serialized per sink) ---
class FileSink : public ISink {
public:
    explicit FileSink(const std::string &path) : path_(path) {
        file_.open(path_, std::ios_base::app);
        if (!file_.is_open())
            failed_ = true;
    }

    void write(const std::string &formatted) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (failed_ || !file_.is_open()) {
            return;
        }
        file_ << formatted;
        file_.flush();
        if (!file_.good()) {
            failed_ = true;
        }
    }

private:
    std::string path_;
    std::ofstream file_;
    bool failed_{false};
    std::mutex mutex_;
};

// --- Logger implementation ---
Logger::Logger(std::string name)
    : name_(std::move(name)), level_(LogLevel::Warning), formatter_(std::make_shared<DefaultFormatter>(MessageLog)) {}

void Logger::setLevel(LogLevel level) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    level_ = level;
}

void Logger::addSink(std::shared_ptr<ISink> sink) {
    if (sink == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(config_mutex_);
    sinks_.push_back(std::move(sink));
}

void Logger::clearSinks() {
    std::lock_guard<std::mutex> lock(config_mutex_);
    sinks_.clear();
}

void Logger::setFormatter(std::shared_ptr<IFormatter> formatter) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    formatter_ = formatter ? std::move(formatter) : std::make_shared<DefaultFormatter>(MessageLog);
}

void Logger::setFormat(LoggerFormat format) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    formatter_ = std::make_shared<DefaultFormatter>(format);
}

// --- Registry ---
Logger &Logging::getLogger(std::string_view name) {
    std::string key(name);
    if (key.empty())
        key = "default";
    std::lock_guard<std::mutex> lock(registry_mutex_);
    auto iter = loggers_.find(key);
    if (iter != loggers_.end()) {
        return *iter->second;
    }
    auto logger = std::make_unique<Logger>(key);
    logger->addSink(std::make_shared<ConsoleSink>(ConsoleSink::Stream::Stdout));
    Logger *ptr = logger.get();
    loggers_[key] = std::move(logger);
    return *ptr;
}

// --- Factory helpers (optional; can be in header if needed for external sink creation) ---
std::shared_ptr<ISink> makeConsoleSink(bool std_error) {
    return std::make_shared<ConsoleSink>(std_error ? ConsoleSink::Stream::Stderr : ConsoleSink::Stream::Stdout);
}
std::shared_ptr<ISink> makeFileSink(const std::string &path) { return std::make_shared<FileSink>(path); }

} // namespace vernon
