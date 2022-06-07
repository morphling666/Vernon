#include <fstream>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>
using namespace std;
using namespace cv;

int main() {
	ifstream file("../models/cave/siEoZ_2K_Albedo.jpg");
	if(!file.is_open()){
		cerr << "file not exist" <<endl;
		return 0;
	}
	vector<char> data;
	file >> std::noskipws;
	std::copy(std::istream_iterator<char>(file), std::istream_iterator<char>(), std::back_inserter(data));

	Mat img = imdecode(Mat(data), 1);
	imshow("Image from Char Array", img);
	waitKey(0);
	return 0;
}
