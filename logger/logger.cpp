#include "logger.h"
#include <cstdlib>
#include <ctime>

namespace Vernon {

Logger::Logger(const std::string_view &name)
    : logger_name(name), level(VERNON_WARNING), message_format(LOGGING_MESSAGE), stream_type(STANDARD_OUT) {}

void Logger::setStream(LoggerStreamType type, const std::string &filename) {
    stream_type = type;
    if (type == USER_FILE) {
        if (file_path.has_value()) {
            if (log_file.is_open() && file_path.value() != filename) {
                log_file.close();
            }
        }
        file_path = filename;
        log_file.open(file_path.value(), std::ios_base::app);
    }
}

std::ostream &Logger::getStream() {
    switch (stream_type) {
    case STANDARD_OUT:
        return std::cout;
    case STANDARD_ERR:
        return std::cerr;
    case USER_FILE:
        return log_file.is_open() ? log_file : std::cout;
    default:
        return std::cout;
    }
}

std::string Logger::getCurrentTimeString() {
    // time_t tm;
    // time(&tm);
    // char time_str[128];
    // ctime_r(&tm, time_str);
    // std::string time_string(time_str);
    // time_string[time_string.length() - 1] = ' ';
    // return time_string;
    return "";
}

std::string Logger::getLoggingLevelString() {
    std::string level_str = " [UNKNOW]: ";
    switch (level) {
    case VERNON_DEBUG:
        level_str = " [DEBUG]: ";
        break;
    case VERNON_INFO:
        level_str = " [INFO]: ";
        break;
    case VERNON_WARNING:
        level_str = " [WARNING]: ";
        break;
    case VERNON_ERROR:
        level_str = " [ERROR]: ";
        break;
    case VERNON_FATAL:
        level_str = " [FATAL]: ";
        break;
    }
    return level_str;
}

Logger::~Logger() {
    if (stream_type == USER_FILE && log_file.is_open())
        log_file.close();
}

} // namespace Vernon
