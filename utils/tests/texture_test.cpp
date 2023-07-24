#include "render/texture.h"
#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
using namespace std;
using namespace cv;

int main() {
    ifstream file("../models/cave/siEoZ_2K_Albedo.jpg");
    if (!file.is_open()) {
        cerr << "file not exist" << endl;
        return 0;
    }
    vector<char> data;
    file >> std::noskipws;
    std::copy(std::istream_iterator<char>(file), std::istream_iterator<char>(), std::back_inserter(data));

    Mat img = imdecode(Mat(data), 1);
    // imshow("Image from Char Array", img);
    // waitKey(0);
    TextureEntry tex;
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    tex.loadTexture(img, {{GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_WRAP_S, GL_REPEAT},
                          {GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR},
                          {GL_TEXTURE_MAG_FILTER, GL_LINEAR}});
    std::cout << tex.texture_id << std::endl;
    return 0;
}
