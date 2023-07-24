#ifndef STRING_UTILS_H
#define STRING_UTILS_H
#include <string>
#include <vector>

namespace Vernon {
namespace Utils {

std::vector<std::string> splitString(const std::string &str_to_split, const std::string &split_str);

}
} // namespace Vernon

#endif
