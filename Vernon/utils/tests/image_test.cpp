#include "utils/image.h"
#include "utils/string_utils.h"

#include <gtest/gtest.h>
#include <iostream>
using namespace Vernon;

TEST(ImageTest, PixelSetRead) {
    size_t width = 100;
    size_t height = 100;
    Eigen::VectorX<size_t> size(2);
    size(0) = width;
    size(1) = height;
    Utils::Image image(size, 4, Utils::ImageDataType::F32);
    for (size_t i = 0; i < width; ++i) {
        for (size_t j = 0; j < height; ++j) {
            Eigen::VectorXf p(4);
            p(0) = (float)i / width;
            p(1) = (float)j / height;
            p(2) = 0;
            p(3) = 1.0f;
            Eigen::VectorX<size_t> index(2);
            index(0) = i;
            index(1) = j;
            image.setPixel(index, p);
            // Utils::println("pixel={}", image.pixel(index));
        }
    }
    std::list<int> list;
    std::unordered_map<int, std::list<int>::iterator> pos_map;
    for (int i = 0; i < 3; ++i) {
        auto pos = list.insert(list.end(), i);
        pos_map[i] = pos;
    }
    for (auto it = pos_map.begin(); it != pos_map.end(); ++it) {
        Utils::println("val={}", it->first);
        Utils::println("iter val={}", *it->second);
    }
}
