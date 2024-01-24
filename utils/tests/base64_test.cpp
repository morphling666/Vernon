#include "utils/base64.h"
#include <iostream>
using namespace std;

int main() {
    Vernon::Utils::Base64 b;
    vector<uint8_t> plain = {'A', 'B'};
    unique_ptr<vector<uint8_t>> enc = b.encode(plain);
    cout << "enc:" << endl;
    for (size_t i = 0; i < enc->size(); ++i) {
        cout << enc->at(i) << " ";
    }
    cout << endl;
    cout << "dec: " << endl;
    unique_ptr<vector<uint8_t>> dec = b.decode(*enc);
    for (size_t i = 0; i < dec->size(); ++i) {
        cout << dec->at(i) << " ";
    }
    cout << endl;
    return 0;
}
