#include "logger.h"
#include <cstdlib>
#include <ctime>

using namespace std;

namespace Vernon {

Logger::Logger(LoggerLevel l, const std::string &filename) : level(l), file_type(USER_FILE), log_filename(filename) {
    log_file.open(log_filename, ios_base::app);
}

Logger::Logger(LoggerLevel l, LoggerFileType type) : level(l), file_type(type) {}

std::ostream &Logger::getStream() {
    switch (file_type) {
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

std::ostream &Logger::stream(const int line, const std::string &function) {
    time_t tm;
    time(&tm);
    char time_string[128];
    ctime_r(&tm, time_string);
    std::string prefix_out(time_string);
    prefix_out[prefix_out.size() - 1] = ' ';
    prefix_out += "in " + function + ", line: " + std::to_string(line);
    getStream() << prefix_out;
    switch (level) {
    case INFO:
        getStream() << " [INFO]: " << std::flush;
        break;
    case WARNING:
        getStream() << " [WARN]: " << std::flush;
        break;
    case ERROR:
        getStream() << " [ERROR]: " << std::flush;
        break;
    case FATAL:
        getStream() << " [FATAL]: " << std::flush;
        break;
    default:
        getStream() << " [UNKNOW]: " << std::flush;
    }
    return getStream();
}

Logger::~Logger() {
    if (file_type == USER_FILE && log_file.is_open())
        log_file.close();
}

} // namespace Vernon
