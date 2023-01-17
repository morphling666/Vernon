#ifndef LOGGER_H
#define LOGGER_H

#include <fstream>
#include <iostream>

namespace Vernon {

enum LoggerLevel { INFO, WARNING, ERROR, FATAL };

struct OutputLoggerStream {};

class Logger {
public:
    Logger(LoggerLevel l);
    std::ostream &getStream();
    std::ostream &stream(const int line, const std::string &function);
    ~Logger();
    LoggerLevel level;
    std::ofstream log_file;
};

#define VERNON_LOG(level) Logger(level).stream(__LINE__, __FUNCTION__)

} // namespace Vernon

#endif
