#include <iostream>
#include <eigen3/Eigen/Eigen>
using namespace std;

int main() {
	Eigen::Vector3f t(1.0, 1.0, 1.0);
	cout<<t.norm()<<endl;
	return 0;
}
