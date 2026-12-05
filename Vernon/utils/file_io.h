#ifndef VERNON_UTILS_FILE_IO_H
#define VERNON_UTILS_FILE_IO_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace vernon::utils {

inline Result<std::string, std::string> readFile(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open " + path.string());
    }
    std::string contents((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    if (input.bad()) {
        return Err("Cannot read " + path.string());
    }
    return Ok(std::move(contents));
}

/// Writes `contents` unless the file already holds exactly them, so its timestamp moves only when it changes.
inline Result<Unit, std::string> writeFileIfChanged(const std::filesystem::path &path, const std::string &contents) {
    {
        std::ifstream existing(path, std::ios::binary);
        if (existing &&
            std::string((std::istreambuf_iterator<char>(existing)), std::istreambuf_iterator<char>()) == contents) {
            return Ok(unit);
        }
    }
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output.write(contents.data(), static_cast<std::streamsize>(contents.size()))) {
        return Err("Cannot write " + path.string());
    }
    return Ok(unit);
}

} // namespace vernon::utils

#endif
