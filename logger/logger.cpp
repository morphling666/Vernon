#include "logger.h"
#include <cstdlib>
#include <ctime>

using namespace std;

namespace Vernon {

Logger::Logger(LoggerLevel l) : level(l) { log_file.open("vernon.log", ios_base::app); }

std::ostream &Logger::getStream() { return log_file.is_open() ? log_file : std::cout; }

std::ostream &Logger::stream(const int line, const std::string &function) {
    time_t tm;
    time(&tm);
    char time_string[128];
    ctime_r(&tm, time_string);
    getStream() << time_string << "function: " << function << ", line: " << line;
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
    if (log_file.is_open())
        log_file.close();
}

} // namespace Vernon
