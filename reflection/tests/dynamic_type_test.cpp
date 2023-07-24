#include <any>
#include <iostream>
#include <string_view>
#include <unordered_map>
using namespace std;

template <typename T> void insertValue(std::unordered_map<std::string_view, T> &value) { value["k1"] = 1; }

int main() {
    std::unordered_map<std::string_view, std::any> variants;
    return 0;
}
