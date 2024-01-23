#include "utils/string_utils.h"
#include <iostream>
using namespace Vernon;
class A {
public:
    A() : val(10) {}
    friend std::ostream &operator<<(std::ostream &o, const A &a) {
        o << a.val;
        return o;
    }
    int val;
};
int main() {
    std::string str = "  kk   jj  s  w  ";
    std::vector<std::string> res = Vernon::Utils::splitString(str, "jj");
    for (int i = 0; i < res.size(); ++i)
        std::cout << i << ", " << res[i] << std::endl;
    std::cout << Utils::format("{},{},{}", 0, 2, 3) << std::endl;
    Utils::print("{}{}{}{}\n", 3, 4, A());
    return 0;
}
