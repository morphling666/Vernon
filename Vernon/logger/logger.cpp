#include "logger.h"
#include <cstdlib>
#include <ctime>
#include <locale>

namespace vernon {

Logger::Logger(const std::string_view &name)
    : logger_name(name), level(LoggerLevel::Warning), message_format(MessageLog),
      stream_type(LoggerStreamType::StandardOut) {}

void Logger::setStream(LoggerStreamType type, const std::string &filename) {
    stream_type = type;
    if (type == LoggerStreamType::UserFile) {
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
    case LoggerStreamType::StandardOut:
        return std::cout;
    case LoggerStreamType::StandardErr:
        return std::cerr;
    case LoggerStreamType::UserFile:
        return log_file.is_open() ? log_file : std::cout;
    default:
        break;
    }
    return std::cout;
}

// cpp reference example of std::strftime
// void utcExample()
// {
//     // Example of the very popular RFC 3339 format UTC time
//     std::time_t time = std::time({});
//     char timeString[std::size("yyyy-mm-ddThh:mm:ssZ")];
//     std::strftime(std::data(timeString), std::size(timeString),
//                   "%FT%TZ", std::gmtime(&time));
//     std::cout << timeString << '\n';
// }

// int main()
// {
//     std::time_t t = std::time(nullptr);
//     char mbstr[100];

//     if (std::strftime(mbstr, sizeof(mbstr), "%A %c", std::localtime(&t)))
//         std::cout << mbstr << '\n';

//     std::locale::global(std::locale("ja_JP.utf8"));
//     if (std::strftime(mbstr, sizeof(mbstr), "%A %c", std::localtime(&t)))
//         std::cout << mbstr << '\n';

//     utcExample();
// }

std::string Logger::getCurrentTimeString() {
    std::time_t t = std::time(nullptr);
    char mbstr[100];

    if (std::strftime(mbstr, sizeof(mbstr), "%A %c", std::localtime(&t)))
        return std::string(mbstr);
    return "";
}

std::string Logger::getLoggingLevelString() {
    std::string level_str = " [UNKNOWN]: ";
    switch (level) {
    case LoggerLevel::Debug:
        level_str = " [DEBUG]: ";
        break;
    case LoggerLevel::Info:
        level_str = " [INFO]: ";
        break;
    case LoggerLevel::Warning:
        level_str = " [WARNING]: ";
        break;
    case LoggerLevel::Error:
        level_str = " [ERROR]: ";
        break;
    case LoggerLevel::Fatal:
        level_str = " [FATAL]: ";
        break;
    default:
        break;
    }
    return level_str;
}

Logger::~Logger() {
    if (stream_type == LoggerStreamType::UserFile && log_file.is_open())
        log_file.close();
}

} // namespace vernon
