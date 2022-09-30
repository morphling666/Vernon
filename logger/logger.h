#ifndef LOGGER_H
#define LOGGER_H

#include <iostream>
#include <fstream>

namespace Vernon {

enum LoggerLevel {INFO, WARNING, ERROR, FATAL};

struct OutputLoggerStream {

};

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

}

#endif
