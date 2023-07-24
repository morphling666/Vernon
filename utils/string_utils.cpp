#include "string_utils.h"

namespace Vernon {
namespace Utils {

std::vector<std::string> splitString(const std::string &str_to_split, const std::string &split_str) {
    std::vector<std::string> str_list;
    std::string tmp_str = str_to_split;
    size_t pos;
    while ((pos = tmp_str.find_first_of(split_str)) != std::string::npos) {
        if (pos)
            str_list.emplace_back(tmp_str.substr(0, pos));
        tmp_str = tmp_str.substr(pos + split_str.length());
    }
    if (tmp_str.length())
        str_list.emplace_back(tmp_str);
    return str_list;
}

} // namespace Utils
} // namespace Vernon
