#ifndef LOGGER_H
#define LOGGER_H

#include <fstream>
#include <iostream>

namespace Vernon {

enum LoggerLevel { INFO, WARNING, ERROR, FATAL };
enum LoggerFileType { STANDARD_OUT, STANDARD_ERR, USER_FILE };

struct OutputLoggerStream {};

class Logger {
public:
    Logger(LoggerLevel l, LoggerFileType type = STANDARD_OUT);
    Logger(LoggerLevel l, const std::string &filename);
    std::ostream &getStream();
    std::ostream &stream(const int line, const std::string &function);
    ~Logger();
    LoggerLevel level;
    LoggerFileType file_type;
    // could retarget to user-defined file
    std::string log_filename;
    std::ofstream log_file;
};

#define VERNON_LOG(level) Logger(level).stream(__LINE__, __FUNCTION__)

#define VERNON_LOGTOFILE(level, name) Logger(level, name).stream(__LINE__, __FUNCTION__)
#define VERNON_ERR(level) Logger(level, STANDARD_ERR).stream(__LINE__, __FUNCTION__)
#define VERNON_OUT(level) Logger(level).stream(__LINE__, __FUNCTION__)

} // namespace Vernon

#endif
