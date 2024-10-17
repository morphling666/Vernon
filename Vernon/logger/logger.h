#ifndef LOGGER_H
#define LOGGER_H

#include "utils/string_utils.h"

#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <unordered_map>

namespace Vernon {

enum LoggerLevel { VERNON_DEBUG, VERNON_INFO, VERNON_WARNING, VERNON_ERROR, VERNON_FATAL };
enum LoggerStreamType { STANDARD_OUT, STANDARD_ERR, USER_FILE };

#define LOGGING_MESSAGE 0x1
#define LOGGING_FILE 0x2
#define LOGGING_FUNCTION 0x4
#define LOGGING_TIME 0x8

class Logger {
public:
    Logger(const std::string_view &name);
    void setLevel(LoggerLevel l) { level = l; }
    void setStream(LoggerStreamType type, const std::string &filename = "");
    void setFormat(int format) { message_format = format; }
    template <typename... Args>
    void debug(const std::string &message, const std::string &file, const std::string &function, int line,
               const Args &...args) {
        if (level <= VERNON_DEBUG) {
            print(message, file, function, line, args...);
        }
    }
    template <typename... Args>
    void info(const std::string &message, const std::string &file, const std::string &function, int line,
              const Args &...args) {
        if (level <= VERNON_INFO) {
            print(message, file, function, line, args...);
        }
    }
    template <typename... Args>
    void warning(const std::string &message, const std::string &file, const std::string &function, int line,
                 const Args &...args) {
        if (level <= VERNON_WARNING) {
            print(message, file, function, line, args...);
        }
    }
    template <typename... Args>
    void error(const std::string &message, const std::string &file, const std::string &function, int line,
               const Args &...args) {
        if (level <= VERNON_ERROR) {
            print(message, file, function, line, args...);
        }
    }
    template <typename... Args>
    void fatal(const std::string &message, const std::string &file, const std::string &function, int line,
               const Args &...args) {
        if (level <= VERNON_FATAL) {
            print(message, file, function, line, args...);
        }
    }
    std::ostream &getStream();
    std::string getCurrentTimeString();
    std::string getLoggingLevelString();
    ~Logger();

private:
    template <typename... Args>
    void print(const std::string &message, const std::string &file, const std::string &function, int line,
               const Args &...args) {
        getStream() << getLoggingLevelString();
        if (message_format & LOGGING_TIME) {
            getStream() << getCurrentTimeString() << " ";
        }
        if (message_format & LOGGING_FILE) {
            getStream() << "in " << file << " ";
        }
        if (message_format & LOGGING_FUNCTION) {
            getStream() << "function: " << function << ", line: " << line << ", ";
        }
        if (message_format & LOGGING_MESSAGE) {
            Utils::format(getStream(), message, args...);
            getStream() << std::endl;
        }
    }
    std::string_view logger_name;
    LoggerLevel level;
    int message_format;
    LoggerStreamType stream_type;
    // could retarget to user-defined file
    std::optional<std::string> file_path;
    std::ofstream log_file;
};

class Logging {
public:
    static Logging &instance() {
        static Logging logging;
        return logging;
    }
    Logger &getLogger(const std::string_view &name) {
        if (loggers.find(name) != loggers.end())
            return *loggers[name];
        loggers[name] = std::make_unique<Logger>(name);
        return *loggers[name];
    }

private:
    Logging() {}
    std::unordered_map<std::string_view, std::unique_ptr<Logger>> loggers;
};

#define VLogging Vernon::Logging::instance()

#define VDebug(message, ...) debug(message, __FILE__, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VInfo(message, ...) info(message, __FILE__, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VWarning(message, ...) warning(message, __FILE__, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VError(message, ...) error(message, __FILE__, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VFatal(message, ...) fatal(message, __FILE__, __FUNCTION__, __LINE__, ##__VA_ARGS__)

} // namespace Vernon

#endif
