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
#define LOGGING_FUNCTION 0x2
#define LOGGING_TIME 0x4

class Logger {
public:
    Logger(const std::string_view &name);
    void setLevel(LoggerLevel l) { level = l; }
    void setStream(LoggerStreamType type, const std::string &filename = "");
    void setFormat(int format) { message_format = format; }
    template <typename... Args>
    void debug(const std::string &message, const std::string &function, int line, const Args &...args) {
        if (level <= VERNON_DEBUG) {
            print(message, function, line, args...);
        }
    }
    template <typename... Args>
    void info(const std::string &message, const std::string &function, int line, const Args &...args) {
        if (level <= VERNON_INFO) {
            print(message, function, line, args...);
        }
    }
    template <typename... Args>
    void warning(const std::string &message, const std::string &function, int line, const Args &...args) {
        if (level <= VERNON_WARNING) {
            print(message, function, line, args...);
        }
    }
    template <typename... Args>
    void error(const std::string &message, const std::string &function, int line, const Args &...args) {
        if (level <= VERNON_ERROR) {
            print(message, function, line, args...);
        }
    }
    template <typename... Args>
    void fatal(const std::string &message, const std::string &function, int line, const Args &...args) {
        if (level <= VERNON_FATAL) {
            print(message, function, line, args...);
        }
    }
    std::ostream &getStream();
    std::string getCurrentTimeString();
    std::string getLoggingLevelString();
    ~Logger();

private:
    void print(std::vector<std::string> &list, int &index) { getStream() << list[index] << std::endl; }
    template <typename T> void print(std::vector<std::string> &list, int &index, const T &t) {
        if (index >= list.size()) {
            getStream() << t;
        } else {
            getStream() << list[index] << t;
        }
        if (index < list.size() - 1) {
            getStream() << list[index + 1];
        }
        getStream() << std::endl;
    }
    template <typename T, typename... Args>
    void print(std::vector<std::string> &list, int &index, const T &t, const Args &...rest) {
        if (index >= list.size()) {
            getStream() << t;
        } else {
            getStream() << list[index] << t;
        }
        ++index;
        print(list, index, rest...);
    }
    template <typename... Args>
    void print(const std::string &message, const std::string &function, int line, const Args &...args) {
        getStream() << getLoggingLevelString();
        if (message_format & LOGGING_TIME) {
            getStream() << getCurrentTimeString() << " ";
        }
        if (message_format & LOGGING_FUNCTION) {
            getStream() << "in " << function << ", line: " << line << ", ";
        }
        if (message_format & LOGGING_MESSAGE) {
            std::vector<std::string> list = Vernon::Utils::splitString(message, "{}");
            int index = 0;
            print(list, index, args...);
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

#define VernonLogging Vernon::Logging::instance()

#define VDebug(message, ...) debug(message, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VInfo(message, ...) info(message, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VWarning(message, ...) warning(message, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VError(message, ...) error(message, __FUNCTION__, __LINE__, ##__VA_ARGS__)
#define VFatal(message, ...) fatal(message, __FUNCTION__, __LINE__, ##__VA_ARGS__)

} // namespace Vernon

#endif
