#ifndef VERNON_IMPORTER_H
#define VERNON_IMPORTER_H

#include "utils/result.hpp"

namespace vernon {

class Importer {
public:
    Importer() = default;
    Result<bool, std::string> load(const std::string &path);
};

} // namespace vernon

#endif