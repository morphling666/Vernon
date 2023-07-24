#include "utils/string_utils.h"
#include <iostream>
int main() {
    std::string str = "  kk   jj  s  w  ";
    std::vector<std::string> res = Vernon::Utils::splitString(str, "jj");
    for (int i = 0; i < res.size(); ++i)
        std::cout << i << ", " << res[i] << std::endl;
    return 0;
}
