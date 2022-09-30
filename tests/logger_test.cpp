#include "logger/logger.h"
using namespace std;
using namespace Vernon;

int main() {
	std::string str("ssss");
	int a = 10;
	VERNON_LOG(ERROR) << a << std::endl;
	VERNON_LOG(INFO) << str << std::endl;
	return 0;
}
